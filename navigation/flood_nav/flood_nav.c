#include "flood_nav.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define FLOOD_NAV_CAPACITY (FLOOD_NAV_MAX_COLS * FLOOD_NAV_MAX_ROWS)
#define FLOOD_NAV_INFINITY UINT16_MAX

static flood_nav_config_t flood_nav_config;
static flood_nav_location_t flood_nav_location;
static uint8_t flood_nav_edges[FLOOD_NAV_CAPACITY][4];
static uint16_t flood_nav_distance[FLOOD_NAV_CAPACITY];
static uint16_t flood_nav_queue[FLOOD_NAV_CAPACITY];
static uint8_t flood_nav_initialized;
static uint8_t flood_nav_location_valid;

_Static_assert(FLOOD_NAV_CAPACITY < UINT16_MAX, "BFS indices must fit uint16_t");
_Static_assert((FLOOD_NAV_MAX_COLS - 1U) * UINT16_MAX <= INT32_MAX,
               "Coordinates must fit int32_t");
_Static_assert((FLOOD_NAV_MAX_ROWS - 1U) * UINT16_MAX <= INT32_MAX,
               "Coordinates must fit int32_t");

static uint8_t flood_nav_cell_valid(flood_nav_cell_t cell,
                                   const flood_nav_config_t *config)
{
    return (uint8_t)(cell.col >= 1U && cell.col <= config->cols &&
                     cell.row >= 1U && cell.row <= config->rows);
}

static uint16_t flood_nav_index(flood_nav_cell_t cell)
{
    return (uint16_t)((cell.row - 1U) * flood_nav_config.cols + cell.col - 1U);
}

static flood_nav_cell_t flood_nav_cell(uint16_t index)
{
    flood_nav_cell_t cell;
    cell.col = (uint16_t)(index % flood_nav_config.cols + 1U);
    cell.row = (uint16_t)(index / flood_nav_config.cols + 1U);
    return cell;
}

static uint8_t flood_nav_neighbor(flood_nav_cell_t cell,
                                  flood_nav_direction_t direction,
                                  flood_nav_cell_t *neighbor)
{
    *neighbor = cell;
    switch (direction) {
    case FLOOD_NAV_NORTH:
        if (cell.row == 1U) { return 0U; }
        neighbor->row--;
        break;
    case FLOOD_NAV_EAST:
        if (cell.col == flood_nav_config.cols) { return 0U; }
        neighbor->col++;
        break;
    case FLOOD_NAV_SOUTH:
        if (cell.row == flood_nav_config.rows) { return 0U; }
        neighbor->row++;
        break;
    case FLOOD_NAV_WEST:
        if (cell.col == 1U) { return 0U; }
        neighbor->col--;
        break;
    default:
        return 0U;
    }
    return 1U;
}

flood_nav_result_t flood_nav_init(const flood_nav_config_t *config)
{
    uint16_t i;
    uint16_t cells;
    if (config == NULL || config->cols == 0U || config->rows == 0U ||
        config->cols > FLOOD_NAV_MAX_COLS || config->rows > FLOOD_NAV_MAX_ROWS ||
        config->cell_mm == 0U || config->lookahead_mm == 0U ||
        (unsigned int)config->initial_heading > (unsigned int)FLOOD_NAV_WEST ||
        !flood_nav_cell_valid(config->start, config) ||
        !flood_nav_cell_valid(config->goal, config)) {
        return FLOOD_NAV_ERR_ARGUMENT;
    }
    flood_nav_config = *config;
    memset(flood_nav_edges, 0, sizeof(flood_nav_edges));
    cells = (uint16_t)(config->cols * config->rows);
    for (i = 0U; i < cells; i++) {
        unsigned int d;
        for (d = 0U; d < 4U; d++) {
            flood_nav_cell_t neighbor;
            if (!flood_nav_neighbor(flood_nav_cell(i),
                                    (flood_nav_direction_t)d, &neighbor)) {
                flood_nav_edges[i][d] = (uint8_t)FLOOD_NAV_WALL;
            }
        }
    }
    memset(&flood_nav_location, 0, sizeof(flood_nav_location));
    flood_nav_location.heading = config->initial_heading;
    flood_nav_location_valid = 0U;
    flood_nav_initialized = 1U;
    return FLOOD_NAV_READY;
}

flood_nav_result_t flood_nav_observe(flood_nav_cell_t cell,
                                   flood_nav_direction_t direction,
                                   flood_nav_edge_t edge)
{
    flood_nav_cell_t neighbor;
    if (!flood_nav_initialized) { return FLOOD_NAV_ERR_NOT_INITIALIZED; }
    if (!flood_nav_cell_valid(cell, &flood_nav_config) ||
        (unsigned int)direction > (unsigned int)FLOOD_NAV_WEST ||
        (unsigned int)edge > (unsigned int)FLOOD_NAV_WALL) {
        return FLOOD_NAV_ERR_ARGUMENT;
    }
    if (!flood_nav_neighbor(cell, direction, &neighbor)) {
        return edge == FLOOD_NAV_WALL ? FLOOD_NAV_READY : FLOOD_NAV_ERR_BOUNDARY;
    }
    flood_nav_edges[flood_nav_index(cell)][direction] = (uint8_t)edge;
    flood_nav_edges[flood_nav_index(neighbor)][((unsigned int)direction + 2U) % 4U]
        = (uint8_t)edge;
    return FLOOD_NAV_READY;
}

flood_nav_result_t flood_nav_set_location(const flood_nav_location_t *location)
{
    if (!flood_nav_initialized) { return FLOOD_NAV_ERR_NOT_INITIALIZED; }
    if (location == NULL ||
        !flood_nav_cell_valid(location->cell, &flood_nav_config) ||
        (unsigned int)location->heading > (unsigned int)FLOOD_NAV_WEST ||
        location->at_goal_center > 1U || location->stopped > 1U) {
        return FLOOD_NAV_ERR_ARGUMENT;
    }
    flood_nav_location = *location;
    flood_nav_location_valid = 1U;
    return FLOOD_NAV_READY;
}

static void flood_nav_build_distance_field(uint16_t cells, uint16_t goal)
{
    uint16_t head = 0U;
    uint16_t tail = 0U;
    unsigned int d;
    uint16_t i;
    for (i = 0U; i < cells; i++) { flood_nav_distance[i] = FLOOD_NAV_INFINITY; }
    flood_nav_distance[goal] = 0U;
    flood_nav_queue[tail++] = goal;
    while (head < tail) {
        uint16_t index = flood_nav_queue[head++];
        for (d = 0U; d < 4U; d++) {
            flood_nav_cell_t neighbor;
            uint16_t next;
            if (flood_nav_edges[index][d] == (uint8_t)FLOOD_NAV_WALL ||
                !flood_nav_neighbor(flood_nav_cell(index),
                                    (flood_nav_direction_t)d, &neighbor)) {
                continue;
            }
            next = flood_nav_index(neighbor);
            if (flood_nav_distance[next] != FLOOD_NAV_INFINITY) { continue; }
            flood_nav_distance[next] = (uint16_t)(flood_nav_distance[index] + 1U);
            flood_nav_queue[tail++] = next;
        }
    }
}

/* Check the segment against every crossed grid edge. At a corner both edges
 * must be clear, which conservatively rejects squeezing through a wall tip. */
static uint8_t flood_nav_segment_clear(flood_nav_cell_t start_cell,
                                      int32_t start_east, int32_t start_north,
                                      flood_nav_cell_t target_cell,
                                      uint16_t *unknown_edges)
{
    float scale = (float)flood_nav_config.cell_mm;
    float x0 = (float)start_east / scale + (float)flood_nav_config.start.col - 0.5f;
    float y0 = (float)flood_nav_config.start.row - 0.5f - (float)start_north / scale;
    float x1 = (float)target_cell.col - 0.5f;
    float y1 = (float)target_cell.row - 0.5f;
    float dx = x1 - x0;
    float dy = y1 - y0;
    float tx_delta = (dx == 0.0f) ? HUGE_VALF : fabsf(1.0f / dx);
    float ty_delta = (dy == 0.0f) ? HUGE_VALF : fabsf(1.0f / dy);
    int col = (int)start_cell.col - 1;
    int row = (int)start_cell.row - 1;
    int step_x = (dx > 0.0f) ? 1 : ((dx < 0.0f) ? -1 : 0);
    int step_y = (dy > 0.0f) ? 1 : ((dy < 0.0f) ? -1 : 0);
    float tx = (step_x == 0) ? HUGE_VALF :
        (((step_x > 0 ? (float)(col + 1) : (float)col) - x0) / dx);
    float ty = (step_y == 0) ? HUGE_VALF :
        (((step_y > 0 ? (float)(row + 1) : (float)row) - y0) / dy);
    uint16_t unknown = 0U;

    if (unknown_edges != NULL) { *unknown_edges = 0U; }
    if (col < 0 || col >= (int)flood_nav_config.cols ||
        row < 0 || row >= (int)flood_nav_config.rows) { return 0U; }

    while ((tx < 1.0f || ty < 1.0f) && (col != (int)target_cell.col - 1 ||
                                        row != (int)target_cell.row - 1)) {
        flood_nav_cell_t cell;
        uint16_t index;
        uint8_t cross_x = (uint8_t)(tx <= ty && tx < 1.0f);
        uint8_t cross_y = (uint8_t)(ty <= tx && ty < 1.0f);
        cell.col = (uint16_t)(col + 1);
        cell.row = (uint16_t)(row + 1);
        index = flood_nav_index(cell);
        if (cross_x != 0U) {
            unsigned int direction = (step_x > 0) ? FLOOD_NAV_EAST : FLOOD_NAV_WEST;
            if (flood_nav_edges[index][direction] == (uint8_t)FLOOD_NAV_WALL) { return 0U; }
            if (flood_nav_edges[index][direction] == (uint8_t)FLOOD_NAV_UNKNOWN) { unknown++; }
        }
        if (cross_y != 0U) {
            unsigned int direction = (step_y > 0) ? FLOOD_NAV_SOUTH : FLOOD_NAV_NORTH;
            if (flood_nav_edges[index][direction] == (uint8_t)FLOOD_NAV_WALL) { return 0U; }
            if (flood_nav_edges[index][direction] == (uint8_t)FLOOD_NAV_UNKNOWN) { unknown++; }
        }
        if (cross_x != 0U) { col += step_x; tx += tx_delta; }
        if (cross_y != 0U) { row += step_y; ty += ty_delta; }
        if (col < 0 || col >= (int)flood_nav_config.cols ||
            row < 0 || row >= (int)flood_nav_config.rows) { return 0U; }
    }
    if (unknown_edges != NULL) { *unknown_edges = unknown; }
    return 1U;
}

flood_nav_result_t flood_nav_next(flood_nav_step_t *out)
{
    uint16_t cells;
    uint16_t i;
    uint16_t current;
    uint16_t goal;
    flood_nav_cell_t route_cell;
    flood_nav_direction_t first_direction = flood_nav_location.heading;
    uint8_t first = 1U;
    uint8_t found_target = 0U;
    flood_nav_step_t target;
    flood_nav_step_t best_target;

    if (!flood_nav_initialized) { return FLOOD_NAV_ERR_NOT_INITIALIZED; }
    if (out == NULL) { return FLOOD_NAV_ERR_ARGUMENT; }
    if (!flood_nav_location_valid) { return FLOOD_NAV_NEED_LOCATION; }
    current = flood_nav_index(flood_nav_location.cell);
    goal = flood_nav_index(flood_nav_config.goal);
    if (current == goal && flood_nav_location.at_goal_center != 0U &&
        flood_nav_location.stopped != 0U) { return FLOOD_NAV_FINISHED; }
    cells = (uint16_t)(flood_nav_config.cols * flood_nav_config.rows);
    flood_nav_build_distance_field(cells, goal);
    if (flood_nav_distance[current] == FLOOD_NAV_INFINITY) {
        return FLOOD_NAV_NO_PATH;
    }
    if (current == goal) {
        target.cell = flood_nav_config.goal;
        target.direction = flood_nav_location.heading;
        target.east_mm = ((int32_t)target.cell.col - (int32_t)flood_nav_config.start.col)
                         * (int32_t)flood_nav_config.cell_mm;
        target.north_mm = ((int32_t)flood_nav_config.start.row - (int32_t)target.cell.row)
                          * (int32_t)flood_nav_config.cell_mm;
        target.is_goal = 1U;
        target.unknown_edges = 0U;
        *out = target;
        return FLOOD_NAV_READY;
    }

    route_cell = flood_nav_location.cell;
    for (i = 0U; i < cells; i++) {
        uint16_t route_index = flood_nav_index(route_cell);
        uint16_t best_distance = FLOOD_NAV_INFINITY;
        unsigned int best_direction = 4U;
        unsigned int d;
        flood_nav_cell_t next_cell = route_cell;
        for (d = 0U; d < 4U; d++) {
            flood_nav_cell_t neighbor;
            uint16_t distance;
            if (flood_nav_edges[route_index][d] == (uint8_t)FLOOD_NAV_WALL ||
                !flood_nav_neighbor(route_cell, (flood_nav_direction_t)d, &neighbor)) {
                continue;
            }
            distance = flood_nav_distance[flood_nav_index(neighbor)];
            if (distance >= flood_nav_distance[route_index]) { continue; }
            if (distance < best_distance || (distance == best_distance &&
                ((first != 0U && d == (unsigned int)flood_nav_location.heading) ||
                 (best_direction != (unsigned int)flood_nav_location.heading &&
                  d < best_direction)))) {
                best_distance = distance;
                best_direction = d;
                next_cell = neighbor;
            }
        }
        if (best_direction == 4U) { break; }
        if (first != 0U) {
            first_direction = (flood_nav_direction_t)best_direction;
            first = 0U;
        }
        route_cell = next_cell;
        {
            float east = ((float)route_cell.col - (float)flood_nav_config.start.col)
                         * (float)flood_nav_config.cell_mm;
            float north = ((float)flood_nav_config.start.row - (float)route_cell.row)
                          * (float)flood_nav_config.cell_mm;
            float dx = east - (float)flood_nav_location.east_mm;
            float dy = north - (float)flood_nav_location.north_mm;
            float distance = sqrtf(dx * dx + dy * dy);
            uint16_t unknown = 0U;
            if (flood_nav_segment_clear(flood_nav_location.cell,
                                        flood_nav_location.east_mm,
                                        flood_nav_location.north_mm,
                                        route_cell, &unknown) == 0U) {
                break;
            }
            target.cell = route_cell;
            target.direction = first_direction;
            target.east_mm = (int32_t)east;
            target.north_mm = (int32_t)north;
            target.is_goal = (uint8_t)(flood_nav_index(route_cell) == goal);
            target.unknown_edges = unknown;
            if (found_target == 0U || distance <= (float)flood_nav_config.lookahead_mm) {
                found_target = 1U;
                best_target = target;
            }
            if (distance > (float)flood_nav_config.lookahead_mm) { break; }
        }
        if (flood_nav_index(route_cell) == goal) { break; }
    }
    if (found_target == 0U) { return FLOOD_NAV_NO_PATH; }
    *out = best_target;
    return best_target.unknown_edges == 0U ? FLOOD_NAV_READY : FLOOD_NAV_READY_UNVERIFIED;
}
