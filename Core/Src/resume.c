/* Reset checkpoint and stopped-car scan-to-map matching. No heap, flash writes
 * or scheduler calls. The lidar task owns the map copy. STOP only revokes the
 * permit: a preempted writer can never republish that permit. */
#include "resume.h"
#include "sensor_filter.h"
#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include <stdlib.h>

#define PERMIT 0x414d5231u
#define CLAIMED 0x55534544u
#define COMMIT 0x4d415031u
#define FORMAT 0x00010002u
static struct {
  _Atomic uint32_t permit, commit;
  uint32_t crc;
  resume_image_t im;
} saved __attribute__((section(".noinit"),aligned(4)));
static uint32_t last_save;
static int warm;
static const char *refusal;
const char *resume_refusal(void) { return refusal; }

static uint32_t crc32(const void *data, size_t len)
{
  const unsigned char *p = data;
  uint32_t c = ~0u;
  while (len--) {
    c ^= *p++;
    for (int i=0; i<8; ++i) c = (c>>1) ^ (0xedb88320u & (0u-(c&1u)));
  }
  return ~c;
}
void resume_cancel(void) { atomic_store(&saved.permit, 0); }
void resume_boot(int watchdog_only)
{
  warm = watchdog_only;
  refusal=NULL;
  if (!warm) resume_cancel();
}
void resume_arm(const ui_config_t *cfg, maze_cell_t goal)
{
  resume_cancel();
  atomic_store(&saved.commit, 0);
  saved.im.config = *cfg;
  saved.im.goal = goal;
  saved.im.format = FORMAT;
  last_save = 0;
  atomic_store(&saved.permit, PERMIT);
}
void resume_save(const pose_t *p, uint32_t t)
{
  if (atomic_load(&saved.permit)!=PERMIT || !p->valid || t-p->stamp_ms>50u ||
      t-last_save<500u || !ogm_version()) return;
  last_save=t;
  atomic_store(&saved.commit,0);
  if (!ogm_export(&saved.im.map)) return;
  maze_walls_export(saved.im.walls);
  saved.im.scan_ms=t;
  saved.im.pose=*p;
  saved.crc=crc32(&saved.im,sizeof(saved.im));
  atomic_store(&saved.commit,COMMIT);
}
const resume_image_t *resume_claim(const ui_config_t *cfg)
{
  if (!warm) return NULL;
  warm=0;
  /* Consume before validation or any work that can itself trip the IWDG. */
  uint32_t prev=atomic_exchange(&saved.permit,CLAIMED);
  if (prev!=PERMIT) refusal=prev==CLAIMED?"attempt already used":"no active trip";
  else if (atomic_load(&saved.commit)!=COMMIT || saved.im.format!=FORMAT ||
           saved.crc!=crc32(&saved.im,sizeof(saved.im))) refusal="incomplete/incompatible checkpoint or bad CRC";
  else if (memcmp(cfg,&saved.im.config,sizeof(*cfg))) refusal="field changed";
  if (refusal) return NULL;
  return &saved.im;
}

/* Fixed 15 degree sensor bins. Score wall endpoints AND intervening free
 * space. Unknown space is never positive evidence. Search the entire saved
 * window, not just the stale odometry neighbourhood. */
typedef struct { int16_t x,y; } offset_t;
static offset_t rays[36][24]; /* offsets in cells, heading sampled every 10 deg */
static int enough(const uint16_t *r)
{
  unsigned count=0, sectors=0;
  for (int i=0;i<24;i++) if (r[i]>=SCAN_MIN_RANGE_MM && r[i]<=2500) { count++; sectors |= 1u<<(i/6); }
  return count>=16 && sectors==15;
}
static uint8_t wall_cells[OGM_MAX_ROWS][(OGM_MAX_COLS + 7U) / 8U];

static int cell(const ogm_image_t *m,int x,int y)
{
  if (x<0 || y<0 || x>=m->cfg.window.cols || y>=m->cfg.window.rows) return 0;
  if (wall_cells[y][x >> 3] & (1U << (x & 7))) { return OGM_OCC_LOGODDS; }
  return m->cells[y][x];
}
static void offsets(offset_t *o,const uint16_t *r,float h,int cw)
{
  for (int i=0;i<24;i++) {
    float a=(h+(cw?-15:15)*i)*0.01745329252f;
    o[i].x=(int16_t)lroundf(cosf(a)*r[i]/OGM_RES_MM);
    o[i].y=(int16_t)lroundf(sinf(a)*r[i]/OGM_RES_MM);
  }
}
static int score(const ogm_image_t *m,const uint16_t *r,const offset_t *o,int x,int y)
{
  int hits=0, free_rays=0, used=0, quadrants=0;
  if (cell(m,x,y)>OGM_FREE_LOGODDS) return 0;
  for (int i=0;i<24;i++) if (r[i]>=SCAN_MIN_RANGE_MM && r[i]<=2500) {
    int dx=o[i].x,dy=o[i].y, a=x+dx,b=y+dy;
    used++;
    if (cell(m,x+dx/2,y+dy/2)<=OGM_FREE_LOGODDS) free_rays++;
    if (cell(m,a,b)>=OGM_OCC_LOGODDS) { hits+=2; quadrants |= 1<<(i/6); }
    else if (cell(m,a-1,b)>=OGM_OCC_LOGODDS || cell(m,a+1,b)>=OGM_OCC_LOGODDS ||
             cell(m,a,b-1)>=OGM_OCC_LOGODDS || cell(m,a,b+1)>=OGM_OCC_LOGODDS) hits++;
  }
  if (!used || free_rays*4<used*3 || quadrants!=15) return 0;
  return hits*100/(2*used);
}
int resume_locate(const resume_image_t *im,const uint16_t r[24],pose_t *out,resume_poll_t poll)
{
  maze_walls_rasterize(wall_cells);
  const ogm_image_t *m=&im->map;
  const ogm_window_t *w=&m->cfg.window;
  if (!enough(r)) return 0;
  for(int h=0;h<36;h++) offsets(rays[h],r,h*10,m->cfg.lidar_cw);
  int bx=(int)floorf((im->pose.x_mm-w->min_x_mm)/OGM_RES_MM);
  int by=(int)floorf((im->pose.y_mm-w->min_y_mm)/OGM_RES_MM);
  int bh=((int)lroundf(im->pose.heading_deg/10)+360)%36;
  int best=score(m,r,rays[bh],bx,by);
  for(int pass=0;pass<2;pass++) for(int y=0;y<w->rows;y++) {
    if (poll && poll()) return -1;
    for(int x=0;x<w->cols;x++) {
      if(cell(m,x,y)>OGM_FREE_LOGODDS) continue;
      for(int h=0;h<36;h++) {
        if(pass && abs(x-bx)<=2 && abs(y-by)<=2 && (abs(h-bh)<=1 || abs(h-bh)==35)) continue;
        int s=score(m,r,rays[h],x,y);
        if(!pass && s>best) {best=s;bx=x;by=y;bh=h;}
        if(pass && s>=best-10) return 0; /* competing corridor/orientation */
      }
    }
    if (!pass && y+1==w->rows && best<75) return 0;
  }
  *out=im->pose;
  out->x_mm=w->min_x_mm+(bx+0.5f)*OGM_RES_MM;
  out->y_mm=w->min_y_mm+(by+0.5f)*OGM_RES_MM;
  out->heading_deg=(float)((bh>18?bh-36:bh)*10);
  return 1;
}
int resume_confirm(const resume_image_t *im,const uint16_t r[24],const pose_t *at)
{
  maze_walls_rasterize(wall_cells);
  offset_t o[24];
  if (!enough(r)) return 0;
  offsets(o,r,at->heading_deg,im->map.cfg.lidar_cw);
  return score(&im->map,r,o,(int)floorf((at->x_mm-im->map.cfg.window.min_x_mm)/OGM_RES_MM),
               (int)floorf((at->y_mm-im->map.cfg.window.min_y_mm)/OGM_RES_MM))>=75;
}
