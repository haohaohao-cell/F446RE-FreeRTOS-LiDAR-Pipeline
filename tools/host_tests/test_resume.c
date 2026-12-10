/* Exercise actual retained-image code across simulated resets, not a copy of
 * the state machine. Asymmetric echoes uniquely identify the first room;
 * duplicating it must invalidate the match, even with an exact prior. */
#include "resume.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static resume_image_t fixture;
static ui_config_t cfg={.cols=5,.rows=5,.cell_mm=700};
static maze_cell_t goal={4,3};
static pose_t old={.x_mm=25,.y_mm=25,.heading_deg=90,.valid=1,.stamp_ms=900};
static int abort_search(void) { return 1; }
static void save(void) { resume_arm(&cfg,goal); resume_save(&old,910); }
int main(void)
{
  uint16_t r[24]={275,678,451,502,389,713,265,481,749,593,316,661,
                  433,309,728,472,341,579,631,274,391,712,538,607}; pose_t match;
  ogm_image_t *m=&fixture.map;
  m->cfg.window=(ogm_window_t){-1000,-1000,80,40}; m->cfg.lidar_cw=1; m->version=137;
  fixture.pose=old;
  /* Actual pose is x=125, y=75, heading=0, not the checkpoint seed. */
  for(int i=0;i<24;i++) {
    float a=-i*15.0f*0.01745329252f;
    int dx=(int)lroundf(r[i]*cosf(a)/50),dy=(int)lroundf(r[i]*sinf(a)/50);
    m->cells[21+dy][22+dx]=60;
    m->cells[21+dy/2][22+dx/2]=-60;
  }
  m->cells[21][22]=-60;
  ogm_init(); assert(ogm_restore(m,&m->cfg));
  save(); resume_boot(1);
  const resume_image_t *im=resume_claim(&cfg);
  assert(im && im->goal.col==4 && im->goal.row==3 && im->pose.stamp_ms==900 && im->scan_ms==910);
  ogm_init(); assert(ogm_version()==0 && ogm_restore(&im->map,&m->cfg));
  static ogm_image_t restored;
  assert(ogm_export(&restored) && restored.version==137 && !memcmp(restored.cells,m->cells,sizeof(m->cells)));
  int found=resume_locate(im,r,&match,NULL);
  assert(found==1 && match.x_mm==125 && match.y_mm==75 && match.heading_deg==0);
  assert(resume_confirm(im,r,&match));
  assert(resume_locate(im,r,&match,abort_search)==-1);
  resume_boot(1); assert(!resume_claim(&cfg)); /* reset while localizing */
  save(); resume_boot(0); assert(!resume_claim(&cfg));
  save(); resume_cancel(); resume_boot(1); assert(!resume_claim(&cfg));
  save(); resume_boot(1); cfg.cell_mm++; assert(!resume_claim(&cfg)); cfg.cell_mm--;
  resume_arm(&cfg,goal); resume_boot(1); assert(!resume_claim(&cfg)); /* never committed */
  save(); ((resume_image_t *)im)->map.cells[0][0]^=1; resume_boot(1); assert(!resume_claim(&cfg));
  for(int y=0;y<40;y++) memcpy(&m->cells[y][40],m->cells[y],40);
  assert(!resume_locate(&fixture,r,&match,NULL)); /* identical room, 2 m apart */
  memset(r,0,sizeof(r)); assert(!resume_locate(&fixture,r,&match,NULL));
  maze_field_t field = { .cols = 5, .rows = 5, .cell_mm = 700,
                         .start = {1, 5}, .goal = {4, 3}, .initial_heading = MAZE_NORTH };
  ogm_config_t window;
  uint8_t bits[MAZE_WALL_BITMAP_BYTES] = {1};
  maze_init();
  assert(!maze_begin(&field) && !maze_ogm_window(&window, NULL) && !ogm_begin(&window));
  assert(maze_walls_restore(bits));
  ogm_note_wall_update();
  save();
  maze_walls_clear();
  resume_boot(1);
  im = resume_claim(&cfg);
  assert(im && !memcmp(bits, im->walls, sizeof(bits)));
  assert(maze_walls_restore(im->walls) && maze_wall_count() == 1);
  save();
  ((resume_image_t *)im)->walls[0] ^= 1U;
  resume_boot(1);
  assert(!resume_claim(&cfg));
  save();
  ((resume_image_t *)im)->format = 0x00010001U;
  resume_boot(1);
  assert(!resume_claim(&cfg));
  puts("PASS: recovery checkpoint, map restore, global scan uniqueness, timeout and cancellation");
  return 0;
}
