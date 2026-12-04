#ifndef W4_MAZE_H
#define W4_MAZE_H
#include "w4_nav.h"
#include "w4_noetic_motion.h"
/* Path task owns mapping/full-route planning; control owns tracking/stopping. */
void W4Maze_Point(float angle,float mm,unsigned quality,bool start,uint32_t now);
void W4Maze_Poll(const W4NavSnapshot *nav);
void W4Maze_Begin(uint32_t id,bool returning,bool auto_return);
void W4Maze_Reset(float home_x_m,float home_y_m,bool maze_bounds);
void W4Maze_GetHome(float *x_m,float *y_m);
bool W4Maze_HasBounds(void);
bool W4Maze_AutoReturnPending(void);
void W4Maze_TriggerAutoReturn(uint32_t id);
bool W4Maze_Active(uint32_t id);
bool W4Maze_Returning(void);
bool W4Maze_Fresh(uint32_t now);
bool W4Maze_ImmediateBlocked(void);
bool W4Maze_FinalLeg(void);
void W4Maze_RequestReplan(void);
bool W4Maze_HasNewRoute(uint32_t id,uint32_t loaded_seq);
bool W4Maze_LoadRoute(uint32_t id,const W4Pose *pose,bool hot_swap,uint32_t *loaded_seq);
W4NoeticCommand W4Maze_Track(const W4Pose *pose,float speed,float dt);
typedef struct {
    float front_m; /* +/-35 deg ahead */
    float fl_m;    /* +25..+85 deg (left-front tire flank) */
    float fr_m;    /* -85..-25 deg (right-front tire flank) */
    float rear_m;  /* 145..215 deg behind (reverse safety) */
    uint32_t stamp_ms;
    bool valid;
} W4MazeProximity;

bool W4Maze_GetProximity(W4MazeProximity *out,uint32_t now_ms);
/* side: -1 = left bump, +1 = right bump, 0 = front/center bump. */
void W4Maze_NotifyBump(const W4Pose *bump_pose,int8_t side);
bool W4Maze_GoalClamped(void);
unsigned W4Maze_RouteCount(void);
unsigned W4Maze_TrailCount(void);
float W4Maze_IcpThetaRad(void);
#endif
