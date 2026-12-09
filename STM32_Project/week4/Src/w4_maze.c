#ifdef W4_MAZE
#include "w4_maze.h"
#include "w4_rtos.h"
#include "w4_noetic_motion.h"
#include "planner_algo.h"
#include "path_smoother.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

enum { WIDTH=MAX_GRID_SIZE, CENTER=WIDTH/2, CELLS=WIDTH*WIDTH, BEAMS=240 };
enum { TRAIL_MAX=256 };
#define CELL_M PLANNER_MAP_RES
/* C1 Standard Scan angles increase clockwise viewed from above. */
#ifndef W4_C1_ANGLE_SIGN
#define W4_C1_ANGLE_SIGN (-1)
#endif
#ifndef W4_C1_FORWARD_OFFSET_M
#define W4_C1_FORWARD_OFFSET_M 0.0f
#endif
#ifndef W4_C1_LEFT_OFFSET_M
#define W4_C1_LEFT_OFFSET_M 0.0f
#endif
/* Optional constant LiDAR range bias subtraction (metres). Keep 0.0f until
   confirmed with a ruler; field logs showed ~+0.23 m inward wall bowing. */
#ifndef W4_LIDAR_RANGE_OFFSET_M
#define W4_LIDAR_RANGE_OFFSET_M 0.0f
#endif
enum { RAY_EMPTY=-32768 };
typedef struct { int16_t ox_mm,oy_mm,x_mm,y_mm; } Ray;
typedef struct {
    Ray ray[BEAMS];
    uint8_t hit[(BEAMS+7)/8];
    unsigned count;
    uint32_t stamp,epoch;
} Scan;
static bool ray_hit(const Scan *s,unsigned b) { return (s->hit[b/8] & (1U<<(b%8)))!=0; }
static void ray_set_hit(Scan *s,unsigned b) { s->hit[b/8]|=(uint8_t)(1U<<(b%8)); }
static bool ray_valid(const Ray *r) { return r->ox_mm!=RAY_EMPTY; }
static Scan accumulating,published,working;
static bool synchronized,ready,ack_pending;
static volatile uint32_t epoch,scan_epoch,active,last_scan;
static volatile bool fresh,need_leg,immediate_blocked,final_leg,returning_mode;
static volatile bool auto_return_mode,auto_return_trigger;
static volatile uint32_t auto_return_cmd_id;
static float home_x,home_y;
static volatile bool bounds_active;
/* Allow +/-0.25 m tolerance around the nominal [0.0, 3.5] m 5x5 maze so a few
   degrees of start placement skew never pinches the outer corridor shut while
   still keeping A* from routing outside the maze perimeter (< 2*0.175 m). */
#define MAZE_WORLD_MIN_X (-0.25f)
#define MAZE_WORLD_MAX_X 3.75f
#define MAZE_WORLD_MIN_Y (-0.25f)
#define MAZE_WORLD_MAX_Y 3.75f
static volatile uint32_t route_seq;
/* Persistent 5 cm map and planner share packed evidence; no duplicated map. */
static uint8_t grid[MAX_MAP_BYTES];
static ServerMap planner_map={.grid=grid,.res=CELL_M,.grid_size=WIDTH};
static uint8_t changed_rows[(WIDTH+7)/8];
static float offset_x,offset_y,offset_theta;
static float tf_cos=1.0f,tf_sin=0.0f;
static float map_shift_x,map_shift_y;
static volatile float track_speed_mps;
static bool occupied(int i) { return map_state(&planner_map,i)>=4; }
static bool observed_free(int i) { return map_state(&planner_map,i)==1; }
static uint8_t vis_of(unsigned st) { return st>=4U?2U:(st>=1U?1U:0U); }
static char vis_char(uint8_t v) { return v==2U?'#':v==1U?'.':'?'; }

/* Compact incremental map-diff queue (576 B) for low-latency 10 Hz PC updates. */
enum { DIFF_CAP=192, DIFF_WALL_RESERVE=64 };
typedef struct { uint8_t row,col,vis; } MapDiff;
static MapDiff diff_buf[DIFF_CAP];
static unsigned diff_head,diff_count;
static void diff_clear(void) { diff_head=0; diff_count=0; }
static void diff_push(uint8_t row,uint8_t col,uint8_t vis,bool wall_change) {
    unsigned limit=wall_change?DIFF_CAP:(DIFF_CAP-DIFF_WALL_RESERVE);
    if(diff_count>=limit) return;
    unsigned idx=(diff_head+diff_count)%DIFF_CAP;
    diff_buf[idx]=(MapDiff){row,col,vis};
    ++diff_count;
}
static void set_icp_tf(float ox,float oy,float th) {
    offset_x=ox; offset_y=oy; offset_theta=th;
    tf_cos=cosf(th); tf_sin=sinf(th);
}
static void odom_to_map(float ox,float oy,float *mx,float *my) {
    *mx=tf_cos*ox-tf_sin*oy+offset_x;
    *my=tf_sin*ox+tf_cos*oy+offset_y;
}
static void map_to_odom(float mx,float my,float *ox,float *oy) {
    float dx=mx-offset_x, dy=my-offset_y;
    *ox=tf_cos*dx+tf_sin*dy;
    *oy=-tf_sin*dx+tf_cos*dy;
}
static void update_map_shift(const W4Pose *p) {
    float mx,my;
    odom_to_map(p->x_m,p->y_m,&mx,&my);
    map_shift_x=mx-p->x_m;
    map_shift_y=my-p->y_m;
}
PlannerMemoryPool g_mem_pool;
/* Two transient bits/cell, overlaid with A* nodes between searches. */
#define scan_flags ((uint8_t *)w4_planner_nodes)
_Static_assert((CELLS+3)/4<=sizeof w4_planner_nodes,"scan scratch capacity");
static void scan_mark(int i,unsigned flag) { scan_flags[i/4]|=flag<<((i%4)*2); }
static Point2D raw_path[MAX_PATH_LEN],previous_path[MAX_PATH_LEN],route[MAX_PATH_LEN];
static unsigned previous_len,route_len;
static volatile bool route_ready;
static bool route_is_trail_fallback;
static uint32_t plan_stamp,last_plan_scan;
static bool waiting_for_route;
static uint32_t wait_report_stamp;
static uint8_t blocked_streak;
static const char *plan_failure="NO_ROUTE";
static volatile unsigned route_index;
static Point2D track_aim;
static bool aim_valid;
static unsigned route_number;

/* Real-time 4-sector proximity from raw LiDAR scans (2nd-nearest point per
   sector rejects single-ray outliers while keeping zero-lag wall awareness). */
typedef struct { float min1[4],min2[4]; uint32_t epoch; } ProxAccum;
static ProxAccum prox_acc;
static W4MazeProximity prox_pub;
static uint32_t prox_pub_epoch;

/* Bump stamp passed from W4ControlTask -> W4PathTask after backoff recovery. */
static volatile bool bump_pending;
static float bump_x,bump_y,bump_theta;
static int8_t bump_side;

/* Goal safe clamping state when user target falls inside/within 15 cm of a wall. */
static volatile bool goal_clamped;
static float clamped_goal_x,clamped_goal_y;
#define GOAL_CLAMP_MAX_R_M 0.35f

/* Compact ICP reference cloud in mm (4 bytes/point, fits 240 beams in 960 B). */
typedef struct { int16_t x_mm,y_mm; } PointMm;
static PointMm reference[BEAMS];
static unsigned reference_count;
static float ref_x,ref_y,ref_heading;
static float prev_scan_x,prev_scan_y,prev_scan_heading;
static bool have_prev_scan_pose;

/* Traversed breadcrumb trail in mm (1 KB total) for guaranteed RETURN fallback. */
static int16_t trail_x[TRAIL_MAX],trail_y[TRAIL_MAX];
static unsigned trail_len;

static int coordinate(float v) { return CENTER+(int)floorf(v/CELL_M+0.50001f); }
static int cell(int x,int y) {
    return x>=0 && x<WIDTH && y>=0 && y<WIDTH ? x*WIDTH+y : -1;
}
static int index_at(float x,float y) { return cell(coordinate(x),coordinate(y)); }
bool W4Maze_Active(uint32_t id) { return id && active==id; }
bool W4Maze_Returning(void) { return returning_mode; }
bool W4Maze_Fresh(uint32_t now) { return fresh && scan_epoch==epoch && now-last_scan<=450U; }
bool W4Maze_ImmediateBlocked(void) { return immediate_blocked; }
bool W4Maze_FinalLeg(void) { return final_leg; }
void W4Maze_RequestReplan(void) { need_leg=true; }
bool W4Maze_GoalClamped(void) { return goal_clamped; }
unsigned W4Maze_TrailCount(void) { return trail_len; }
float W4Maze_IcpThetaRad(void) { return offset_theta; }
void W4Maze_GetHome(float *x_m,float *y_m) {
    uint32_t key=W4Port_Lock();
    float hx=home_x, hy=home_y;
    W4Port_Unlock(key);
    if(x_m) *x_m=hx;
    if(y_m) *y_m=hy;
}
bool W4Maze_HasBounds(void) { return bounds_active; }
bool W4Maze_AutoReturnPending(void) { return auto_return_mode && !returning_mode; }
void W4Maze_TriggerAutoReturn(uint32_t id) {
    uint32_t key=W4Port_Lock();
    if(active==id && auto_return_mode && !returning_mode) {
        auto_return_mode=false;
        auto_return_trigger=true;
        auto_return_cmd_id=id;
        route_ready=false;
        immediate_blocked=false;
        need_leg=true;
    }
    W4Port_Unlock(key);
}

static void prox_clear(ProxAccum *a,uint32_t ep) {
    for(unsigned s=0;s<4;++s) { a->min1[s]=9.99f; a->min2[s]=9.99f; }
    a->epoch=ep;
}
static void prox_add(ProxAccum *a,unsigned s,float d) {
    if(d<a->min1[s]) { a->min2[s]=a->min1[s]; a->min1[s]=d; }
    else if(d<a->min2[s]) { a->min2[s]=d; }
}
static float prox_pick(const ProxAccum *a,unsigned s) {
    return a->min2[s]<9.0f ? a->min2[s] : a->min1[s];
}
bool W4Maze_GetProximity(W4MazeProximity *out,uint32_t now_ms) {
    if(!out) return false;
    uint32_t key=W4Port_Lock();
    W4MazeProximity snap=prox_pub;
    uint32_t pe=prox_pub_epoch;
    uint32_t ep=epoch;
    W4Port_Unlock(key);
    if(!snap.valid || pe!=ep || now_ms-snap.stamp_ms>500U) {
        *out=(W4MazeProximity){9.99f,9.99f,9.99f,9.99f,0,false};
        return false;
    }
    *out=snap;
    return true;
}
void W4Maze_NotifyBump(const W4Pose *bump_pose,int8_t side) {
    if(!bump_pose || !isfinite(bump_pose->x_m) || !isfinite(bump_pose->y_m) ||
       !isfinite(bump_pose->theta_rad)) return;
    uint32_t key=W4Port_Lock();
    bump_x=bump_pose->x_m;
    bump_y=bump_pose->y_m;
    bump_theta=bump_pose->theta_rad;
    bump_side=side;
    bump_pending=true;
    route_ready=false;
    immediate_blocked=false;
    need_leg=true;
    W4Port_Unlock(key);
}

static void trail_reset(void) {
    float hx,hy;
    W4Maze_GetHome(&hx,&hy);
    trail_x[0]=(int16_t)lroundf(hx*1000.0f);
    trail_y[0]=(int16_t)lroundf(hy*1000.0f);
    trail_len=1;
}
static void trail_record(float x_m,float y_m) {
    if(!isfinite(x_m)||!isfinite(y_m)) return;
    /* Mark the robot's traversed 3x3 footprint (15x15 cm) as observed free
       (unless confirmed wall) so fine 5 cm grids never leave '?' pinholes
       along the return corridor back to (0,0). */
    float mx,my;
    odom_to_map(x_m,y_m,&mx,&my);
    int cx=coordinate(mx), cy=coordinate(my);
    for(int dx=-1;dx<=1;++dx) for(int dy=-1;dy<=1;++dy) {
        int ci=cell(cx+dx,cy+dy);
        if(ci>=0 && !occupied(ci)) {
            unsigned prev_st=map_state(&planner_map,ci);
            map_set_state(&planner_map,ci,1);
            if(vis_of(prev_st)!=1U) {
                unsigned r=(unsigned)(cy+dy), c=(unsigned)(cx+dx);
                changed_rows[r/8]|=(uint8_t)(1U<<(r%8));
                diff_push((uint8_t)r,(uint8_t)c,1U,false);
            }
        }
    }
    /* Only record outbound breadcrumbs; return detours/recoveries must never
       append loops onto the explored outbound trail back to HOME. */
    if(returning_mode) return;
    if(trail_len==0) trail_reset();
    int32_t xm=lroundf(x_m*1000.0f), ym=lroundf(y_m*1000.0f);
    if(xm<-30000||xm>30000||ym<-30000||ym>30000) return;
    int32_t dx=xm-trail_x[trail_len-1], dy=ym-trail_y[trail_len-1];
    if(dx*dx+dy*dy < 100*100) return;
    if(trail_len>=TRAIL_MAX) {
        /* Compact by keeping origin and every 2nd breadcrumb. */
        unsigned w=1;
        for(unsigned r=2;r<trail_len;r+=2) {
            trail_x[w]=trail_x[r]; trail_y[w]=trail_y[r]; ++w;
        }
        trail_len=w;
    }
    trail_x[trail_len]=(int16_t)xm;
    trail_y[trail_len]=(int16_t)ym;
    ++trail_len;
}

void W4Maze_Begin(uint32_t id,bool returning,bool auto_return) {
    active=id; returning_mode=returning; ack_pending=true;
    immediate_blocked=false; blocked_streak=0; previous_len=0; route_number=0;
    waiting_for_route=false; route_ready=false; route_is_trail_fallback=false; need_leg=true;
    goal_clamped=false;
    uint32_t key=W4Port_Lock();
    auto_return_mode=(!returning && auto_return);
    auto_return_trigger=false;
    auto_return_cmd_id=0;
    bump_pending=false;
    W4Port_Unlock(key);
    plan_stamp=W4Port_Millis()-300U; last_plan_scan=UINT32_MAX;
}
/* Called by the control task under W4Port_Lock when the odometry origin changes. */
void W4Maze_Reset(float home_x_m,float home_y_m,bool maze_bounds) {
    ++epoch; active=0; fresh=false; route_ready=false; route_is_trail_fallback=false; aim_valid=false;
    immediate_blocked=false; returning_mode=false; blocked_streak=0;
    auto_return_mode=false; auto_return_trigger=false; auto_return_cmd_id=0;
    home_x=home_x_m; home_y=home_y_m; bounds_active=maze_bounds;
    goal_clamped=false; bump_pending=false; prox_pub.valid=false;
}

static void scan_clear(Scan *s,uint32_t ep) {
    memset(s->hit,0,sizeof s->hit);
    for(unsigned i=0;i<BEAMS;++i) s->ray[i].ox_mm=RAY_EMPTY;
    s->count=0; s->stamp=0; s->epoch=ep;
}
void W4Maze_Point(float angle,float mm,unsigned quality,bool start,uint32_t now) {
    static uint32_t scan_start;
    static W4Pose deskew_prev;
    static float deskew_vx,deskew_vy;
    static bool have_deskew;
    if(start) {
        if(synchronized && accumulating.epoch==epoch && accumulating.count>=24 &&
           now-scan_start<=600U) {
            accumulating.stamp=now;
            W4MazeProximity next_prox={
                .front_m=prox_pick(&prox_acc,0),
                .fl_m=prox_pick(&prox_acc,1),
                .fr_m=prox_pick(&prox_acc,2),
                .rear_m=prox_pick(&prox_acc,3),
                .stamp_ms=now,
                .valid=true
            };
            uint32_t key=W4Port_Lock();
            published=accumulating;
            ready=true;
            prox_pub=next_prox;
            prox_pub_epoch=accumulating.epoch;
            W4Port_Unlock(key);
        }
        scan_clear(&accumulating,epoch);
        prox_clear(&prox_acc,epoch);
        scan_start=now;
        synchronized=true;
    }
    if(!synchronized || !quality || mm<50 || angle<0 || angle>=360) return;
    /* Bench telemetry showed a weak, repeating return near 0.33 m.
       Drop it before choosing a beam and do not clear space along it. */
    if(quality<=4 && mm>=300.0f && mm<=390.0f) return;
    float distance=fminf(mm*0.001f-W4_LIDAR_RANGE_OFFSET_M,6.0f);
    if(distance<0.05f) return;
    /* Update raw body-frame 4-sector proximity before angular binning so tight
       obstacles always trigger even if another ray already filled the bin. */
    float rel_deg=(float)W4_C1_ANGLE_SIGN*angle;
    while(rel_deg>180.0f) rel_deg-=360.0f;
    while(rel_deg<=-180.0f) rel_deg+=360.0f;
    if(fabsf(rel_deg)<=35.0f) prox_add(&prox_acc,0,distance);
    if(rel_deg>=25.0f && rel_deg<=85.0f) prox_add(&prox_acc,1,distance);
    if(rel_deg<=-25.0f && rel_deg>=-85.0f) prox_add(&prox_acc,2,distance);
    if(fabsf(rel_deg)>=145.0f) prox_add(&prox_acc,3,distance);
    unsigned bin=(unsigned)(angle*((float)BEAMS/360.0f));
    if(bin>=BEAMS) bin=BEAMS-1U;
    Ray *r=&accumulating.ray[bin];
    if(ray_valid(r)) return;
    W4Pose p;
    if(!W4Pose_GetSnapshot(&p)||!p.valid||now-p.stamp_ms>200) return;
    /* Track world velocity from consecutive 100 Hz pose snapshots for motion deskew. */
    if(!have_deskew || p.stamp_ms!=deskew_prev.stamp_ms) {
        uint32_t dt_ms=p.stamp_ms-deskew_prev.stamp_ms;
        if(have_deskew && dt_ms>0U && dt_ms<=50U) {
            float inv_dt=1000.0f/(float)dt_ms;
            float vx=(p.x_m-deskew_prev.x_m)*inv_dt;
            float vy=(p.y_m-deskew_prev.y_m)*inv_dt;
            if(hypotf(vx,vy)<=1.5f) { deskew_vx=vx; deskew_vy=vy; }
            else { deskew_vx=0.0f; deskew_vy=0.0f; }
        } else {
            deskew_vx=0.0f; deskew_vy=0.0f;
        }
        deskew_prev=p;
        have_deskew=true;
    }
    /* Motion deskew: when points arrive across a real multi-ms scan (now > scan_start),
       extrapolate pose from p.stamp_ms to the 10 ms DMA half-block midpoint (now - 5 ms)
       using odometry velocity and calibrated gyro yaw rate. Instantaneous synthetic
       scans (now == scan_start) keep dt_s = 0. */
    float px=p.x_m, py=p.y_m, pth=p.theta_rad;
    if(now>scan_start && now-p.stamp_ms<=25U) {
        int32_t age_ms=(int32_t)(now-p.stamp_ms)-5;
        float dt_s=(float)age_ms*0.001f;
        if(dt_s<-0.005f) dt_s=-0.005f;
        if(dt_s>0.015f) dt_s=0.015f;
        float wz=0.0f;
        W4ImuSample imu;
        if(W4Imu_GetSnapshot(&imu) && imu.valid && imu.calibrated &&
           now-imu.stamp_ms<=50U && isfinite(imu.gz_rad_s)) {
            wz=imu.gz_rad_s*w4_config.imu_sign;
        }
        pth=W4Wrap(pth+wz*dt_s);
        px+=deskew_vx*dt_s;
        py+=deskew_vy*dt_s;
    }
    float a=pth+W4_C1_ANGLE_SIGN*angle*(W4_PI/180.0f);
    float c=cosf(pth),s=sinf(pth);
    float ox=px+c*W4_C1_FORWARD_OFFSET_M-s*W4_C1_LEFT_OFFSET_M;
    float oy=py+s*W4_C1_FORWARD_OFFSET_M+c*W4_C1_LEFT_OFFSET_M;
    float x=ox+distance*cosf(a), y=oy+distance*sinf(a);
    if(fabsf(ox)>30.0f || fabsf(oy)>30.0f || fabsf(x)>30.0f || fabsf(y)>30.0f) return;
    r->ox_mm=(int16_t)lroundf(ox*1000.0f);
    r->oy_mm=(int16_t)lroundf(oy*1000.0f);
    r->x_mm=(int16_t)lroundf(x*1000.0f);
    r->y_mm=(int16_t)lroundf(y*1000.0f);
    if(mm<=6000) ray_set_hit(&accumulating,bin);
    ++accumulating.count;
}

static bool solve3x3_damped(const float a_in[3][3],const float b_in[3],float out[3]) {
    double m[3][4];
    for(int i=0;i<3;++i) {
        for(int j=0;j<3;++j) m[i][j]=(double)a_in[i][j];
        m[i][3]=(double)b_in[i];
    }
    for(int i=0;i<3;++i) {
        int piv=i;
        for(int j=i+1;j<3;++j)
            if(fabs(m[j][i])>fabs(m[piv][i])) piv=j;
        if(fabs(m[piv][i])<1e-7) return false;
        if(piv!=i) {
            for(int k=i;k<4;++k) {
                double tmp=m[i][k]; m[i][k]=m[piv][k]; m[piv][k]=tmp;
            }
        }
        for(int j=i+1;j<3;++j) {
            double f=m[j][i]/m[i][i];
            for(int k=i;k<4;++k) m[j][k]-=f*m[i][k];
        }
    }
    for(int i=2;i>=0;--i) {
        double s=m[i][3];
        for(int j=i+1;j<3;++j) s-=m[i][j]*(double)out[j];
        out[i]=(float)(s/m[i][i]);
        if(!isfinite(out[i])) return false;
    }
    return true;
}

/* Regularized 3-DOF (x, y, theta) point-to-line ICP pivoted around the robot's
   current position, inspired by NoeticMaze icp_core.c. Corrects both wheel slip
   and accumulated heading drift so walls stay single-cell crisp after turns. */
static void register_scan(const W4Pose *p) {
    if(!reference_count) {
        for(unsigned j=0;j<BEAMS;++j) if(ray_valid(&working.ray[j]) && ray_hit(&working,j)) {
            float mx,my;
            odom_to_map(working.ray[j].x_mm*0.001f,working.ray[j].y_mm*0.001f,&mx,&my);
            PointMm *r=&reference[reference_count++];
            r->x_mm=(int16_t)lroundf(mx*1000.0f);
            r->y_mm=(int16_t)lroundf(my*1000.0f);
        }
        ref_x=prev_scan_x=p->x_m; ref_y=prev_scan_y=p->y_m;
        ref_heading=prev_scan_heading=p->theta_rad;
        have_prev_scan_pose=reference_count>0;
        update_map_shift(p);
        return;
    }
    if(have_prev_scan_pose) {
        float step_d=hypotf(p->x_m-prev_scan_x,p->y_m-prev_scan_y);
        float step_a=fabsf(W4Wrap(p->theta_rad-prev_scan_heading));
        prev_scan_x=p->x_m; prev_scan_y=p->y_m; prev_scan_heading=p->theta_rad;
        if((step_d<0.002f && step_a<0.004f) || step_a>0.14f || step_d>0.15f) {
            update_map_shift(p);
            return;
        }
    } else {
        prev_scan_x=p->x_m; prev_scan_y=p->y_m; prev_scan_heading=p->theta_rad;
        have_prev_scan_pose=true;
    }
    float tx=offset_x,ty=offset_y,tt=offset_theta;
    float rx0=p->x_m, ry0=p->y_m;
    float old_cx,old_cy;
    odom_to_map(rx0,ry0,&old_cx,&old_cy);
    unsigned k_step=reference_count>120U?2U:1U;
    for(unsigned iteration=0;iteration<4 && reference_count>=20;++iteration) {
        float A[3][3]={{0}};
        float B[3]={0};
        unsigned pairs=0;
        float ct=cosf(tt), st=sinf(tt);
        float cx=ct*rx0-st*ry0+tx, cy=st*rx0+ct*ry0+ty;
        for(unsigned j=0;j<BEAMS;++j) {
            Ray *r=&working.ray[j];
            if(!ray_valid(r) || !ray_hit(&working,j)) continue;
            float ox=r->x_mm*0.001f, oy=r->y_mm*0.001f;
            float qx=ct*ox-st*oy+tx, qy=st*ox+ct*oy+ty;
            float best=0.09f*0.09f;
            int best_k=-1;
            for(unsigned k=0;k<reference_count;k+=k_step) {
                float rx=reference[k].x_mm*0.001f, ry=reference[k].y_mm*0.001f;
                float ex=rx-qx, ey=ry-qy, d=ex*ex+ey*ey;
                if(d<best) { best=d; best_k=(int)k; }
            }
            if(best_k<0) continue;
            unsigned k0=(best_k>0)?(unsigned)(best_k-1):(unsigned)best_k;
            unsigned k1=((unsigned)(best_k+1)<reference_count)?(unsigned)(best_k+1):(unsigned)best_k;
            float wx=(reference[k1].x_mm-reference[k0].x_mm)*0.001f;
            float wy=(reference[k1].y_mm-reference[k0].y_mm)*0.001f;
            float wlen=hypotf(wx,wy);
            if(k0==k1 || wlen<0.02f || wlen>0.35f) continue;
            float nx=-wy/wlen, ny=wx/wlen;
            float relx=qx-cx, rely=qy-cy;
            float row[3]={nx,ny,relx*ny-rely*nx};
            float err=(reference[best_k].x_mm*0.001f-qx)*nx + (reference[best_k].y_mm*0.001f-qy)*ny;
            for(int rr=0;rr<3;++rr) {
                for(int cc=rr;cc<3;++cc) A[rr][cc]+=row[rr]*row[cc];
                B[rr]+=row[rr]*err;
            }
            ++pairs;
        }
        if(pairs<16 || (A[0][0]+A[1][1])<12.0f) break;
        A[1][0]=A[0][1]; A[2][0]=A[0][2]; A[2][1]=A[1][2];
        /* Tikhonov damping suppresses corridor-axis slide and open-room spin. */
        A[0][0]+=8.0f; A[1][1]+=8.0f; A[2][2]+=12.0f;
        float delta[3]={0};
        if(!solve3x3_damped(A,B,delta)) break;
        float dtx=fmaxf(-0.025f,fminf(0.025f,0.55f*delta[0]));
        float dty=fmaxf(-0.025f,fminf(0.025f,0.55f*delta[1]));
        float dtt=fmaxf(-0.025f,fminf(0.025f,0.55f*delta[2]));
        float new_tt=W4Wrap(tt+dtt);
        float ncx=cx+dtx, ncy=cy+dty;
        float nct=cosf(new_tt), nst=sinf(new_tt);
        tx=ncx-(nct*rx0-nst*ry0);
        ty=ncy-(nst*rx0+nct*ry0);
        tt=new_tt;
        if(dtx*dtx+dty*dty<1e-7f && fabsf(dtt)<2e-4f) break;
    }
    float nct=cosf(tt), nst=sinf(tt);
    float new_cx=nct*rx0-nst*ry0+tx, new_cy=nst*rx0+nct*ry0+ty;
    if(hypotf(new_cx-old_cx,new_cy-old_cy)<=0.030f &&
       fabsf(W4Wrap(tt-offset_theta))<=0.035f) {
        float clamped_th=fmaxf(-0.25f,fminf(0.25f,tt));
        float sx=fmaxf(-0.18f,fminf(0.18f,new_cx-rx0));
        float sy=fmaxf(-0.18f,fminf(0.18f,new_cy-ry0));
        float fct=cosf(clamped_th), fst=sinf(clamped_th);
        set_icp_tf((rx0+sx)-(fct*rx0-fst*ry0), (ry0+sy)-(fst*rx0+fct*ry0), clamped_th);
    }
    update_map_shift(p);
    if(hypotf(p->x_m-ref_x,p->y_m-ref_y)>0.16f ||
       fabsf(W4Wrap(p->theta_rad-ref_heading))>0.16f) {
        reference_count=0;
        for(unsigned j=0;j<BEAMS;++j) if(ray_valid(&working.ray[j]) && ray_hit(&working,j)) {
            float mx,my;
            odom_to_map(working.ray[j].x_mm*0.001f,working.ray[j].y_mm*0.001f,&mx,&my);
            PointMm *r=&reference[reference_count++];
            r->x_mm=(int16_t)lroundf(mx*1000.0f);
            r->y_mm=(int16_t)lroundf(my*1000.0f);
        }
        ref_x=p->x_m; ref_y=p->y_m; ref_heading=p->theta_rad;
    }
}

static void trace(const Scan *s,unsigned bin) {
    const Ray *r=&s->ray[bin];
    if(!ray_valid(r) || (r->ox_mm==r->x_mm && r->oy_mm==r->y_mm)) return;
    float rox,roy,rx_end,ry_end;
    odom_to_map(r->ox_mm*0.001f,r->oy_mm*0.001f,&rox,&roy);
    odom_to_map(r->x_mm*0.001f,r->y_mm*0.001f,&rx_end,&ry_end);
    bool hit=ray_hit(s,bin);
    int x=coordinate(rox),y=coordinate(roy);
    int ex=coordinate(rx_end),ey=coordinate(ry_end);
    int span_sq=(ex-x)*(ex-x)+(ey-y)*(ey-y);
    bool near_ray=!hit || span_sq<=(int)(1.5f/CELL_M)*(int)(1.5f/CELL_M);
    float vx=rx_end-rox,vy=ry_end-roy,ray_sq=vx*vx+vy*vy;
    int dx=abs(ex-x),dy=-abs(ey-y),sx=x<ex?1:-1,sy=y<ey?1:-1,err=dx+dy;
    for(;;) {
        int i=cell(x,y);
        if(i<0) break;
        if(x==ex && y==ey) break;
        if(map_state(&planner_map,i)==0) {
            map_set_state(&planner_map,i,1);
            changed_rows[(unsigned)y/8]|=(uint8_t)(1U<<((unsigned)y%8));
            diff_push((uint8_t)y,(uint8_t)x,1U,false);
        }
        bool clear=near_ray || abs(x-ex)>1 || abs(y-ey)>1;
        if(!clear) {
            /* Clear an adjacent foreground ghost layer when the ray crosses
               near its centre (|cross| < 0.40 cell) and continues >=0.70 cell
               beyond the centre. Grazing corners keep protection; hits win. */
            float rx=rx_end-(x-CENTER)*CELL_M;
            float ry=ry_end-(y-CENTER)*CELL_M;
            float along=rx*vx+ry*vy,cross=rx*vy-ry*vx;
            float unit=CELL_M*CELL_M*ray_sq;
            clear=along>0 && along*along>0.49f*unit && cross*cross<0.16f*unit;
        }
        if(clear) scan_mark(i,1);
        int twice=2*err;
        if(twice>=dy) { err+=dy; x+=sx; }
        if(twice<=dx) { err+=dx; y+=sy; }
    }
}
/* Publish a rolling snapshot. A lost row is refreshed on the next sweep. */
static void publish_row(uint32_t version) {
    static unsigned row;
    static uint32_t sent;
    static unsigned priority_cursor;
    static bool priority_turn;
    uint32_t now=W4Port_Millis();
    /* 100 ms (10 Hz) background row sweep halves BLE bandwidth while 'U' frames
       deliver live wall/floor changes in <=50 ms. */
    if(now-sent<100U) return;
    unsigned selected=row;
    /* New walls get priority; alternate with a full sweep so dropped rows and
       reconnects are repaired even while new walls are being discovered. */
    if(priority_turn) for(unsigned j=0;j<WIDTH;++j) {
        unsigned candidate=(priority_cursor+j)%WIDTH;
        if(changed_rows[candidate/8] & (1U<<(candidate%8))) { selected=candidate; break; }
    }
    char line[288],cells[WIDTH+1];
    for(unsigned x=0;x<WIDTH;++x) {
        int i=cell((int)x,(int)selected);
        cells[x]=occupied(i)?'#':observed_free(i)?'.':'?';
    }
    cells[WIDTH]=0;
    /* Scan age is independent of transport age: cached rows do not make a
       stale scan usable by the controller or appear live on the PC. */
    uint32_t age=fresh && scan_epoch==version ? now-last_scan : UINT32_MAX;
    int len=snprintf(line,sizeof line,"M,%lu,%u,%ld,%ld,%u,%u,%lu,%s\n",
        (unsigned long)version,selected,lroundf(map_shift_x*1000),lroundf(map_shift_y*1000),
        (unsigned)lroundf(CELL_M*1000),CENTER,(unsigned long)age,cells);
    if(len>0 && len<(int)sizeof line && W4Telemetry_SubmitLine(line,(uint16_t)len)) {
        changed_rows[selected/8]&=(uint8_t)~(1U<<(selected%8));
        if(selected==row) row=(row+1)%WIDTH;
        priority_cursor=(selected+1)%WIDTH;
        priority_turn=!priority_turn;
    }
    sent=now;
}
/* Publish compact RLE incremental map updates ('U' frames) every 25 ms so the
   PC frontend reflects newly discovered walls and eroded ghosts at ~10 Hz
   instead of waiting seconds for full 213-row 'M' sweeps. */
static void publish_diff(uint32_t version) {
    static uint32_t sent;
    if(diff_count==0U) return;
    uint32_t now=W4Port_Millis();
    if(now-sent<50U) return;
    uint32_t age=fresh && scan_epoch==version ? now-last_scan : UINT32_MAX;
    char line[288];
    int pos=snprintf(line,sizeof line,"U,%lu,%ld,%ld,%u,%u,%lu,",
        (unsigned long)version,lroundf(map_shift_x*1000),lroundf(map_shift_y*1000),
        (unsigned)lroundf(CELL_M*1000),CENTER,(unsigned long)age);
    if(pos<=0 || pos>=(int)sizeof line-20) return;
    unsigned consumed=0;
    unsigned tokens=0;
    while(consumed<diff_count) {
        MapDiff first=diff_buf[(diff_head+consumed)%DIFF_CAP];
        unsigned run=1;
        while(consumed+run<diff_count) {
            MapDiff next=diff_buf[(diff_head+consumed+run)%DIFF_CAP];
            if(next.row!=first.row || next.vis!=first.vis || next.col!=first.col+run) break;
            ++run;
        }
        char tok[20];
        int tlen=(run>1U)
            ? snprintf(tok,sizeof tok,"%s%u:%u+%u%c",tokens?";":"",(unsigned)first.row,(unsigned)first.col,run,vis_char(first.vis))
            : snprintf(tok,sizeof tok,"%s%u:%u%c",tokens?";":"",(unsigned)first.row,(unsigned)first.col,vis_char(first.vis));
        if(tlen<=0 || pos+tlen+2>=(int)sizeof line) break;
        memcpy(line+pos,tok,(size_t)tlen);
        pos+=tlen;
        consumed+=run;
        ++tokens;
    }
    if(consumed==0U) return;
    line[pos++]='\n';
    line[pos]=0;
    if(W4Telemetry_SubmitLine(line,(uint16_t)pos)) {
        diff_head=(diff_head+consumed)%DIFF_CAP;
        diff_count-=consumed;
    }
    sent=now;
}
/* Publish downsampled planned polyline so PC frontend displays full A* / return path. */
static void publish_path_telemetry(uint32_t now,uint32_t cmd_id) {
    if(!route_ready || route_len<2) return;
    char line[192];
    int pos=snprintf(line,sizeof line,"D,%lu,MAZE_PATH,%lu,%u",
        (unsigned long)now,(unsigned long)cmd_id,returning_mode?1U:0U);
    if(pos<=0 || pos>=(int)sizeof line) return;
    enum { MAX_TX_PTS=12 };
    unsigned count=route_len<MAX_TX_PTS?route_len:MAX_TX_PTS;
    for(unsigned s=0;s<count;++s) {
        unsigned idx=(s+1==count)?(route_len-1U):(s*(route_len-1U))/(count-1U);
        int added=snprintf(line+pos,sizeof line-(size_t)pos,",%ld,%ld",
            lroundf(route[idx].x*1000.0f),lroundf(route[idx].y*1000.0f));
        if(added<=0 || pos+added+2>=(int)sizeof line) break;
        pos+=added;
    }
    line[pos++]='\n'; line[pos]=0;
    (void)W4Telemetry_SubmitLine(line,(uint16_t)pos);
}
/* NoeticMaze uses positive, x-major planner coordinates; Week4 retains
   its centered y-major telemetry map and +Y initial heading. */
static const float planner_origin=(CENTER+0.5f)*CELL_M;
static bool collision_line(Point2D a,Point2D b,bool is_return,float ignore_start) {
    return bresenham_line_check(&planner_map,a,b,PHYSICAL_RADIUS,ignore_start,is_return);
}
static bool point_is_hard_wall(Point2D pt) {
    int gx=(int)floorf(pt.x/CELL_M), gy=(int)floorf(pt.y/CELL_M);
    if(gx<0 || gy<0 || gx>=WIDTH || gy>=WIDTH) return true;
    return get_grid_val(&planner_map,gx,gy)==1;
}
static bool route_safe(const Point2D *p,unsigned count,bool is_return,
                       bool allow_start_escape,bool allow_goal_escape) {
    if(count<2 || count>MAX_PATH_LEN) return false;
    float total_len=0.0f;
    if(allow_goal_escape) {
        for(unsigned i=1;i<count;++i) {
            if(!isfinite(p[i].x)||!isfinite(p[i].y)) return false;
            total_len+=hypotf(p[i].x-p[i-1].x,p[i].y-p[i-1].y);
        }
    }
    float cum_dist=0.0f;
    for(unsigned i=1;i<count;++i) {
        if(!isfinite(p[i].x)||!isfinite(p[i].y)) return false;
        float seg_len=hypotf(p[i].x-p[i-1].x,p[i].y-p[i-1].y);
        float ignore_start=(allow_start_escape && cum_dist<0.25f)?(0.25f-cum_dist):0.0f;
        float rem_after=total_len-(cum_dist+seg_len);
        float ignore_end=(allow_goal_escape && rem_after<0.25f)?(0.25f-rem_after):0.0f;
        if(ignore_start>0.0f && ignore_start>=seg_len) {
            if(point_is_hard_wall(p[i])) return false;
        } else if(ignore_end>0.0f && ignore_end>=seg_len) {
            if(point_is_hard_wall(p[i])) return false;
        } else if(ignore_end>0.0f && ignore_start<=0.0f) {
            if(collision_line(p[i],p[i-1],is_return,ignore_end)) return false;
        } else {
            if(collision_line(p[i-1],p[i],is_return,ignore_start)) return false;
        }
        cum_dist+=seg_len;
    }
    return true;
}
static void commit_route(const Point2D *src,unsigned length) {
    /* Seqlock write: odd while updating route[], even when published.
       W4ControlTask (higher priority) skips load on odd and hot-swaps on even. */
    route_seq=route_seq+1U;
    memcpy(route,src,(size_t)length*sizeof(Point2D));
    route_len=length;
    route_seq=route_seq+1U;
}
/* Collect up to 3 well-separated safe goal candidates within GOAL_CLAMP_MAX_R_M
   when the requested goal lies inside or within PHYSICAL_RADIUS of a wall.
   Prefers closest to the requested goal, biased toward the robot's approach side. */
static unsigned find_safe_goals(Point2D start,Point2D goal,bool is_return,Point2D out_cands[3]) {
    int gcx=(int)floorf(goal.x/CELL_M), gcy=(int)floorf(goal.y/CELL_M);
    int r_cells=(int)ceilf(GOAL_CLAMP_MAX_R_M/CELL_M);
    float best_score[3]={1e9f,1e9f,1e9f};
    unsigned count=0;
    for(int dx=-r_cells;dx<=r_cells;++dx) {
        for(int dy=-r_cells;dy<=r_cells;++dy) {
            int nx=gcx+dx, ny=gcy+dy;
            if(nx<0 || nx>=WIDTH || ny<0 || ny>=WIDTH) continue;
            Point2D cand={(nx+0.5f)*CELL_M,(ny+0.5f)*CELL_M};
            float d_goal=hypotf(cand.x-goal.x,cand.y-goal.y);
            if(d_goal>GOAL_CLAMP_MAX_R_M+0.005f) continue;
            if(check_collision(&planner_map,cand,PHYSICAL_RADIUS,is_return)) continue;
            float d_start=hypotf(cand.x-start.x,cand.y-start.y);
            /* Slight extra penalty if inside PATH_CLEARANCE_RADIUS so A* prefers
               cleanly reachable cells; approach-side bias avoids jumping behind walls. */
            float tight_pen=check_collision(&planner_map,cand,PATH_CLEARANCE_RADIUS,is_return)?0.04f:0.0f;
            float score=d_goal+0.15f*d_start+tight_pen;
            /* Keep up to 3 distinct candidates (spaced >= 0.09 m apart). */
            bool merged=false;
            for(unsigned k=0;k<count;++k) {
                if(hypotf(cand.x-out_cands[k].x,cand.y-out_cands[k].y)<0.09f) {
                    if(score<best_score[k]) { out_cands[k]=cand; best_score[k]=score; }
                    merged=true;
                    break;
                }
            }
            if(merged) continue;
            if(count<3U) {
                out_cands[count]=cand; best_score[count]=score; ++count;
            } else {
                unsigned worst=0;
                for(unsigned k=1;k<3U;++k) if(best_score[k]>best_score[worst]) worst=k;
                if(score<best_score[worst]) { out_cands[worst]=cand; best_score[worst]=score; }
            }
        }
    }
    /* Sort ascending by score. */
    for(unsigned i=0;i<count;++i) {
        for(unsigned j=i+1;j<count;++j) {
            if(best_score[j]<best_score[i]) {
                float ts=best_score[i]; best_score[i]=best_score[j]; best_score[j]=ts;
                Point2D tp=out_cands[i]; out_cands[i]=out_cands[j]; out_cands[j]=tp;
            }
        }
    }
    return count;
}
static bool plan(float x,float y,float gx,float gy,bool is_return) {
    Point2D start={x+planner_origin,y+planner_origin};
    Point2D goal={gx+planner_origin,gy+planner_origin};
    Point2D effective_goal=goal;
    bool clamped=false;
    bool start_grazing=check_collision(&planner_map,start,PHYSICAL_RADIUS,is_return);
    bool goal_grazing=is_return && !point_is_hard_wall(goal) &&
                      check_collision(&planner_map,goal,PHYSICAL_RADIUS,is_return);
    int count=astar_plan(&planner_map,start,goal,previous_path,(int)previous_len,is_return,raw_path);
    if(count<2) {
        plan_failure=W4Planner_FailureReason();
        if(plan_failure && !strcmp(plan_failure,"GOAL_BLOCKED") &&
           check_collision(&planner_map,goal,PHYSICAL_RADIUS,is_return)) {
            Point2D cands[3];
            unsigned nc=find_safe_goals(start,goal,is_return,cands);
            for(unsigned ci=0;ci<nc;++ci) {
                int c_count=astar_plan(&planner_map,start,cands[ci],previous_path,
                                       (int)previous_len,is_return,raw_path);
                if(c_count>=2 && route_safe(raw_path,(unsigned)c_count,is_return,start_grazing,false)) {
                    count=c_count;
                    effective_goal=cands[ci];
                    clamped=true;
                    goal_grazing=false;
                    plan_failure=NULL;
                    break;
                }
            }
            if(!clamped) plan_failure="GOAL_BLOCKED";
        }
        if(count<2) return false;
    }
    if(!route_safe(raw_path,(unsigned)count,is_return,start_grazing,goal_grazing)) {
        plan_failure="PATH_COLLISION"; return false;
    }
    memcpy(previous_path,raw_path,(size_t)count*sizeof(Point2D));
    previous_len=(unsigned)count;
    int smooth=double_smooth_path(&planner_map,raw_path,count,SAFE_SMOOTH_RAD,is_return,raw_path);
    /* generate_safe_corner_path uses temp_bezier/temp_line, leaving path_buffer_B free. */
    Point2D *cand=g_mem_pool.smooth.path_buffer_B;
    int length=generate_safe_corner_path(&planner_map,raw_path,smooth,0.5f,0.05f,is_return,cand);
    /* Upstream bounded buffers can truncate a long path: never call that arrival.
       Check the endpoint and every connecting segment; fall back to raw A*. */
    if(length<2 || hypotf(cand[length-1].x-effective_goal.x,cand[length-1].y-effective_goal.y)>0.001f ||
       !route_safe(cand,(unsigned)length,is_return,start_grazing,goal_grazing)) {
        length=(int)previous_len;
        cand=previous_path;
    }
    if(length<2 || !route_safe(cand,(unsigned)length,is_return,start_grazing,goal_grazing)) {
        plan_failure="PATH_COLLISION"; return false;
    }
    for(int i=0;i<length;++i) {
        map_to_odom(cand[i].x-planner_origin,cand[i].y-planner_origin,&raw_path[i].x,&raw_path[i].y);
    }
    goal_clamped=clamped;
    map_to_odom(effective_goal.x-planner_origin,effective_goal.y-planner_origin,&clamped_goal_x,&clamped_goal_y);
    commit_route(raw_path,(unsigned)length);
    return true;
}
/* Fallback for RETURN if tight maze walls prevent inflated A*: reverse breadcrumbs to (0,0). */
static bool build_trail_return_route(float cur_x,float cur_y) {
    if(trail_len==0) trail_reset();
    unsigned best_idx=trail_len-1U;
    float best_d2=1e9f;
    for(unsigned i=0;i<trail_len;++i) {
        float dx=cur_x-trail_x[i]*0.001f, dy=cur_y-trail_y[i]*0.001f;
        float d2=dx*dx+dy*dy;
        if(d2<best_d2) { best_d2=d2; best_idx=i; }
    }
    /* If an earlier breadcrumb (closer to HOME) is also within 0.15 m, jump to
       it directly to skip any outbound dead-end loop. */
    for(unsigned i=0;i<best_idx;++i) {
        float dx=cur_x-trail_x[i]*0.001f, dy=cur_y-trail_y[i]*0.001f;
        if(dx*dx+dy*dy <= 0.15f*0.15f) { best_idx=i; break; }
    }
    unsigned out_len=0;
    raw_path[out_len++]=(Point2D){cur_x,cur_y};
    for(int i=(int)best_idx;i>=0 && out_len<MAX_PATH_LEN-1;--i) {
        Point2D next={trail_x[i]*0.001f,trail_y[i]*0.001f};
        Point2D prev=raw_path[out_len-1];
        float d=hypotf(next.x-prev.x,next.y-prev.y);
        if(d<0.02f && i>0) continue;
        if(d>0.10f) {
            int steps=(int)ceilf(d/0.05f);
            for(int s=1;s<steps && out_len<MAX_PATH_LEN-1;++s) {
                float f=(float)s/(float)steps;
                raw_path[out_len++]=(Point2D){prev.x+f*(next.x-prev.x),prev.y+f*(next.y-prev.y)};
            }
        }
        if(out_len<MAX_PATH_LEN) raw_path[out_len++]=next;
    }
    if(out_len<2) {
        float hx,hy;
        W4Maze_GetHome(&hx,&hy);
        raw_path[out_len++]=(Point2D){hx,hy};
    }
    goal_clamped=false;
    commit_route(raw_path,out_len);
    return true;
}
bool W4Maze_HasNewRoute(uint32_t id,uint32_t loaded_seq) {
    uint32_t seq=route_seq;
    return W4Maze_Active(id) && route_ready && (seq & 1U)==0U && seq!=loaded_seq;
}
bool W4Maze_LoadRoute(uint32_t id,const W4Pose *pose,bool hot_swap,uint32_t *loaded_seq) {
    if(!W4Maze_Active(id)||!route_ready) return false;
    uint32_t seq=route_seq;
    if((seq & 1U)!=0U) return false;
    if(hot_swap) W4Noetic_Swap(route,route_len,pose);
    else W4Noetic_Load(route,route_len,pose);
    if(route_seq!=seq) return false;
    if(loaded_seq) *loaded_seq=seq;
    route_index=W4Noetic_Index();
    aim_valid=false;
    return true;
}
W4NoeticCommand W4Maze_Track(const W4Pose *pose,float speed,float dt) {
    W4Noetic_SetGoalTol(returning_mode?0.07f:w4_config.position_tol);
    W4NoeticCommand cmd=W4Noetic_Step(pose,speed,dt);
    uint32_t key=W4Port_Lock();
    track_aim=cmd.lookahead; aim_valid=cmd.valid; route_index=cmd.index;
    track_speed_mps=cmd.valid?fabsf(cmd.v):0.0f;
    W4Port_Unlock(key);
    return cmd;
}
unsigned W4Maze_RouteCount(void) { return route_ready?route_len:0; }

/* Match NoeticMaze: only confirmed inflated walls block forward exploration;
   unknown space does NOT stop the car. During RETURN, unknown space also
   triggers background replanning to stay inside explored corridors. */
static bool remaining_blocked(const W4Pose *pose,bool *near_block) {
    *near_block=false;
    if(route_is_trail_fallback) {
        /* Breadcrumb fallback retraces the already-driven outbound corridor:
           stay committed without halting motors or triggering mid-return
           replans into unexplored space (proximity/stall recovery guards real
           contact). */
        return false;
    }
    uint32_t key=W4Port_Lock();
    unsigned first=route_index+1;
    float v_now=track_speed_mps;
    W4Port_Unlock(key);
    /* Speed-adaptive immediate-stop horizon: 0.32 m at 0.18 m/s, ~0.46 m at 0.35 m/s. */
    float near_thresh=fmaxf(0.32f,0.18f+0.80f*v_now);
    float ax,ay,gx_end,gy_end;
    odom_to_map(pose->x_m,pose->y_m,&ax,&ay);
    odom_to_map(route[route_len-1].x,route[route_len-1].y,&gx_end,&gy_end);
    Point2D a={ax,ay};
    Point2D start_pt={ax+planner_origin,ay+planner_origin};
    Point2D goal_pt={gx_end+planner_origin,gy_end+planner_origin};
    bool start_tight=check_collision(&planner_map,start_pt,PATH_CLEARANCE_RADIUS,false);
    bool start_grazing=start_tight && check_collision(&planner_map,start_pt,PHYSICAL_RADIUS,false);
    bool goal_grazing=returning_mode && !point_is_hard_wall(goal_pt) &&
                      check_collision(&planner_map,goal_pt,PHYSICAL_RADIUS,false);
    bool any_soft_block=false;
    float checked=0.0f;
    float check_horizon=returning_mode?3.0f:fmaxf(1.20f,near_thresh+0.80f);
    for(unsigned i=first;i<route_len;++i) {
        float bx,by;
        odom_to_map(route[i].x,route[i].y,&bx,&by);
        Point2D b={bx,by};
        float length=hypotf(b.x-a.x,b.y-a.y);
        int steps=1+(int)ceilf(length/0.025f);
        for(int j=0;j<=steps;++j) {
            float f=(float)j/steps;
            float dist=checked+f*length;
            if(dist>check_horizon) break;
            float sx=a.x+f*(b.x-a.x), sy=a.y+f*(b.y-a.y);
            int index=index_at(sx,sy);
            Point2D sample={sx+planner_origin,sy+planner_origin};
            float end_dist=hypotf(sx-gx_end,sy-gy_end);
            if(index<0) {
                if(dist<near_thresh) *near_block=true;
                return true;
            }
            /* Immediate stop (near_block) must match plan()/route_safe()'s
               PHYSICAL_RADIUS + 0.25 m start-escape (and RETURN goal-approach)
               grace so a valid route cannot immediately livelock itself. */
            if(!(start_grazing && dist<0.25f) && !(goal_grazing && end_dist<0.25f) &&
               check_collision(&planner_map,sample,PHYSICAL_RADIUS,false)) {
                if(dist<near_thresh) *near_block=true;
                return true;
            }
            /* Soft margin (15.0..17.5 cm) requests background replanning only
               without halting motors, and skips the first 0.25 m when already tight. */
            if(end_dist>=0.10f && !(start_tight && dist<0.25f) &&
               check_collision(&planner_map,sample,PATH_CLEARANCE_RADIUS,false)) {
                any_soft_block=true;
            }
            if(returning_mode && !route_is_trail_fallback && !observed_free(index))
                any_soft_block=true;
        }
        checked+=length; a=b;
        if(checked>=check_horizon) break;
    }
    return any_soft_block;
}
/* Evidence for the next real run: distinguish occupied goal from clearance
   and retain the actual ICP-corrected endpoint and nearest blocking wall. */
static void report_goal_block(const W4NavSnapshot *n,uint32_t now) {
    float gx,gy;
    odom_to_map(n->target_x,n->target_y,&gx,&gy);
    int cx=coordinate(gx),cy=coordinate(gy),bx=0,by=0;
    float nearest=1e9f;
    for(int x=cx-5;x<=cx+5;++x) for(int y=cy-5;y<=cy+5;++y) {
        int i=cell(x,y); if(i<0 || !occupied(i)) continue;
        float dx=(x-CENTER)*CELL_M-gx,dy=(y-CENTER)*CELL_M-gy;
        float d=dx*dx+dy*dy;
        if(d<nearest) { nearest=d; bx=x; by=y; }
    }
    int gi=cell(cx,cy);
    char line[160];
    int len=snprintf(line,sizeof line,"D,%lu,GOAL_CHECK,%lu,%ld,%ld,%ld,%ld,%ld,%u\n",
        (unsigned long)now,(unsigned long)n->cmd_id,lroundf(gx*1000),lroundf(gy*1000),
        lroundf((bx-CENTER)*CELL_M*1000),lroundf((by-CENTER)*CELL_M*1000),
        nearest<1e8f?lroundf(sqrtf(nearest)*1000):-1L,gi>=0 && occupied(gi)?1U:0U);
    if(len>0 && len<(int)sizeof line) (void)W4Telemetry_SubmitLine(line,(uint16_t)len);
}
/* Stamp a temporary confirmed wall cell where the chassis/tire just bumped so
   the immediate replan routes around that corner instead of repeating the impact.
   Uses state=5 (2 clean pass-through scans to clear) and never stamps within
   8 cm of the robot's current pose so START_BLOCKED cannot be self-inflicted. */
static void apply_bump_stamp(float cur_x,float cur_y,float bx,float by,float bth,int8_t side) {
    float bth_map=bth+offset_theta;
    float fx=cosf(bth_map), fy=sinf(bth_map);
    float lx=-fy, ly=fx;
    float fwd=(side==0)?0.13f:0.11f;
    float lat=(side<0)?0.09f:(side>0)?-0.09f:0.0f;
    float bx_m,by_m,px_m,py_m;
    odom_to_map(bx,by,&bx_m,&by_m);
    odom_to_map(cur_x,cur_y,&px_m,&py_m);
    float cx_m=bx_m+fx*fwd+lx*lat;
    float cy_m=by_m+fy*fwd+ly*lat;
    const float offsets[2][2]={{0.0f,0.0f},{0.05f,0.0f}};
    for(unsigned k=0;k<2;++k) {
        float wx=cx_m+fx*offsets[k][0]+lx*offsets[k][1];
        float wy=cy_m+fy*offsets[k][0]+ly*offsets[k][1];
        if(hypotf(wx-px_m,wy-py_m)<0.08f) continue;
        int idx=index_at(wx,wy);
        if(idx<0) continue;
        unsigned st=map_state(&planner_map,idx);
        if(st<5U) {
            map_set_state(&planner_map,idx,5U);
            if(st<4U) {
                unsigned col=(unsigned)idx/WIDTH;
                unsigned row=(unsigned)idx%WIDTH;
                changed_rows[row/8]|=(uint8_t)(1U<<(row%8));
                diff_push((uint8_t)row,(uint8_t)col,2U,true);
            }
        }
    }
    previous_len=0;
    blocked_streak=0;
    waiting_for_route=false;
    last_plan_scan=UINT32_MAX;
    plan_stamp=W4Port_Millis()-1500U;
    need_leg=true;
}
void W4Maze_Poll(const W4NavSnapshot *n) {
    static uint32_t map_epoch;
    static uint32_t last_path_tx;
    uint32_t version=epoch;
    if(map_epoch!=version) {
        uint32_t key=W4Port_Lock();
        bool use_bounds=bounds_active;
        float hx=home_x, hy=home_y;
        W4Port_Unlock(key);
        memset(grid,0,sizeof grid);
        memset(changed_rows,0,sizeof changed_rows);
        diff_clear();
        planner_map.has_bounds=use_bounds;
        planner_map.min_x=MAZE_WORLD_MIN_X+planner_origin;
        planner_map.max_x=MAZE_WORLD_MAX_X+planner_origin;
        planner_map.min_y=MAZE_WORLD_MIN_Y+planner_origin;
        planner_map.max_y=MAZE_WORLD_MAX_Y+planner_origin;
        set_icp_tf(0.0f,0.0f,0.0f);
        map_shift_x=map_shift_y=0;
        track_speed_mps=0;
        reference_count=0; have_prev_scan_pose=false; map_epoch=version;
        previous_len=0; route_ready=false; route_is_trail_fallback=false; aim_valid=false;
        immediate_blocked=false; blocked_streak=0; goal_clamped=false;
        trail_reset();
        char hline[80];
        int hlen=snprintf(hline,sizeof hline,"D,%lu,HOME,%ld,%ld,%u\n",
            (unsigned long)W4Port_Millis(),lroundf(hx*1000.0f),lroundf(hy*1000.0f),
            use_bounds?1U:0U);
        if(hlen>0 && hlen<(int)sizeof hline) (void)W4Telemetry_SubmitLine(hline,(uint16_t)hlen);
    }
    if(n->pose.valid) {
        trail_record(n->pose.x_m,n->pose.y_m);
    }
    uint32_t key=W4Port_Lock();
    bool got=ready;
    if(got) { working=published; ready=false; }
    W4Port_Unlock(key);
    if(got && working.epoch==version && n->pose.valid) {
        register_scan(&n->pose);
        memset(scan_flags,0,(CELLS+3)/4);
        for(unsigned i=0;i<BEAMS;++i) trace(&working,i);
        /* Per-revolution packed occupancy evidence with pass-through ghost erosion:
           - 3 consecutive hit scans confirm '#' (saturating at 6);
           - 3 pass-through scans (with 0 hits in that cell) erode drifted '#'
             layers back to '.' without resetting progress if a ray falls between
             beams; grid pitch is 5 cm with 1.5 deg angular binning;
           - occluded walls (neither hit nor passed through) stay '#' forever. */
        for(unsigned j=0;j<BEAMS;++j) if(ray_valid(&working.ray[j]) && ray_hit(&working,j)) {
            const Ray *ray=&working.ray[j];
            float mx,my;
            odom_to_map(ray->x_mm*0.001f,ray->y_mm*0.001f,&mx,&my);
            int i=index_at(mx,my);
            if(i<0) continue;
            scan_mark(i,2);
        }
        /* Iterate row-major (y outer, x inner) so incremental diff tokens along
           the same row naturally coalesce into compact horizontal RLE runs.
           In static maze mode (planner_map.has_bounds), a confirmed wall hit
           again promotes 6 -> 7 (permanent memory wall) and is never erased back
           to '.', preventing wall gaps that make RETURN re-explore the maze. */
        bool static_maze=planner_map.has_bounds;
        for(unsigned y=0;y<WIDTH;++y) {
            for(unsigned x=0;x<WIDTH;++x) {
                int i=(int)(x*WIDTH+y);
                unsigned state=map_state(&planner_map,i),next=state;
                unsigned flags=(scan_flags[i/4]>>((i%4)*2))&3U;
                if(flags&2U) {
                    if(state>=6U) next=static_maze?7U:6U;
                    else if(state>=4U) next=6U;
                    else if(state==3U) next=6U;
                    else if(state==2U) next=3U;
                    else next=2U;
                } else if(state==7U) {
                    /* Permanent memory wall: never erased by pass-through rays. */
                    next=7U;
                } else if(state>=4U) {
                    bool protect_wall=false;
                    if(static_maze && (flags&1U)) {
                        /* Protect confirmed wall segments touching a locked wall
                           so endpoints/corners never open a gap; isolated bump
                           stamps (state=5) with no locked neighbor still clear. */
                        int n0=cell((int)x-1,(int)y), n1=cell((int)x+1,(int)y);
                        int n2=cell((int)x,(int)y-1), n3=cell((int)x,(int)y+1);
                        protect_wall=(n0>=0 && map_state(&planner_map,n0)==7U) ||
                                     (n1>=0 && map_state(&planner_map,n1)==7U) ||
                                     (n2>=0 && map_state(&planner_map,n2)==7U) ||
                                     (n3>=0 && map_state(&planner_map,n3)==7U);
                    }
                    /* Erode on clean pass-through unless locked/protected; keep
                       unchanged when occluded or missed between beams. */
                    next=((flags&1U) && !protect_wall)?(state==4U?1U:state-1U):state;
                } else if(state==2U || state==3U) next=(flags&1U)?1U:0U;
                uint8_t old_vis=vis_of(state), new_vis=vis_of(next);
                if(old_vis!=new_vis) {
                    bool wall_change=(old_vis==2U || new_vis==2U);
                    if(wall_change) changed_rows[y/8]|=(uint8_t)(1U<<(y%8));
                    /* Never emit transient '?' flickers in incremental 'U' frames. */
                    if(new_vis!=0U) diff_push((uint8_t)y,(uint8_t)x,new_vis,wall_change);
                }
                map_set_state(&planner_map,i,(uint8_t)next);
            }
        }
        scan_epoch=version; last_scan=working.stamp; fresh=true;
        if(W4Maze_Active(n->cmd_id) && n->state==W4_TRACKING && route_ready) {
            bool near_block=false;
            if(remaining_blocked(&n->pose,&near_block)) {
                if(blocked_streak<255) ++blocked_streak;
                if(near_block) {
                    /* Confirmed wall immediately ahead: pause until detour is ready. */
                    immediate_blocked=true;
                    need_leg=true;
                } else if(blocked_streak>=2) {
                    /* Distant wall on route: replan in background while keeping moving! */
                    need_leg=true;
                }
            } else {
                blocked_streak=0;
                if(W4Noetic_OffPath()) need_leg=true;
                /* If we previously clamped the goal due to a wall/ghost, upgrade back
                   to the exact user target as soon as the original goal clears. */
                if(goal_clamped && !returning_mode) {
                    float ogx,ogy;
                    odom_to_map(n->target_x,n->target_y,&ogx,&ogy);
                    Point2D orig={ogx+planner_origin,ogy+planner_origin};
                    if(!check_collision(&planner_map,orig,PHYSICAL_RADIUS,false))
                        need_leg=true;
                }
            }
        }
    }
    bool got_bump=false;
    float bx=0.0f,by=0.0f,bth=0.0f;
    int8_t bside=0;
    key=W4Port_Lock();
    if(bump_pending) {
        got_bump=true;
        bx=bump_x; by=bump_y; bth=bump_theta; bside=bump_side;
        bump_pending=false;
    }
    W4Port_Unlock(key);
    if(got_bump && n->pose.valid && W4Maze_Active(n->cmd_id)) {
        apply_bump_stamp(n->pose.x_m,n->pose.y_m,bx,by,bth,bside);
    }
    bool got_auto_ret=false;
    uint32_t auto_ret_id=0;
    key=W4Port_Lock();
    if(auto_return_trigger) {
        got_auto_ret=true;
        auto_ret_id=auto_return_cmd_id;
        auto_return_trigger=false;
    }
    W4Port_Unlock(key);
    if(got_auto_ret && W4Maze_Active(n->cmd_id) && auto_ret_id==n->cmd_id) {
        returning_mode=true;
        ack_pending=false;
        immediate_blocked=false;
        blocked_streak=0;
        previous_len=0;
        waiting_for_route=false;
        route_ready=false;
        route_is_trail_fallback=false;
        goal_clamped=false;
        plan_stamp=W4Port_Millis()-1500U;
        last_plan_scan=UINT32_MAX;
        need_leg=true;
    }
    /* Fast incremental 'U' diff frames plus rolling 'M' row sweep for self-healing. */
    publish_diff(version);
    publish_row(version);
    static uint32_t last_marker;
    uint32_t marker_now=W4Port_Millis();
    if(n->state==W4_TRACKING && W4Maze_Active(n->cmd_id) && marker_now-last_marker>=100U) {
        key=W4Port_Lock();
        Point2D aim=track_aim; bool have_aim=aim_valid;
        W4Port_Unlock(key);
        if(have_aim) {
            char line[96];
            int len=snprintf(line,sizeof line,"D,%lu,MAZE_LEG,%lu,%ld,%ld\n",
                (unsigned long)marker_now,(unsigned long)n->cmd_id,
                lroundf(aim.x*1000),lroundf(aim.y*1000));
            if(len>0 && len<(int)sizeof line) W4Telemetry_SubmitLine(line,(uint16_t)len);
        }
        last_marker=marker_now;
    }
    if(W4Maze_Active(n->cmd_id) && route_ready &&
       (n->state==W4_TRACKING || n->state==W4_PLANNING) && marker_now-last_path_tx>=1000U) {
        publish_path_telemetry(marker_now,n->cmd_id);
        last_path_tx=marker_now;
    }
    if(!W4Maze_Active(n->cmd_id) || (n->state!=W4_PLANNING && n->state!=W4_TRACKING) || !need_leg) return;
    uint32_t now=W4Port_Millis();
    uint32_t min_interval=(returning_mode && route_ready && !immediate_blocked)?1500U:300U;
    if(now-plan_stamp<min_interval) return;
    if(waiting_for_route && fresh && last_plan_scan==last_scan) return;
    plan_stamp=now; last_plan_scan=last_scan;
    /* Match NoeticMaze: never fail with FAULT 9 when a scan is delayed. Plan on
       the latest map (or breadcrumb fallback for RETURN) and continuously refine. */
    bool ok=false, used_trail=false;
    float sx_m,sy_m,gx_m,gy_m;
    odom_to_map(n->pose.x_m,n->pose.y_m,&sx_m,&sy_m);
    if(returning_mode) {
        float hx,hy;
        W4Maze_GetHome(&hx,&hy);
        odom_to_map(hx,hy,&gx_m,&gy_m);
        /* Return strictly inside explored corridors (is_return=true); never
           gamble into unexplored '?' space via plan(..., false). If explored
           A* cannot connect, retrace the clean outbound breadcrumb trail. */
        ok=plan(sx_m,sy_m,gx_m,gy_m,true);
        if(!ok) {
            if(route_ready && route_is_trail_fallback && !W4Noetic_OffPath()) {
                need_leg=false;
                return;
            }
            ok=build_trail_return_route(n->pose.x_m,n->pose.y_m);
            used_trail=ok;
        }
    } else {
        odom_to_map(n->target_x,n->target_y,&gx_m,&gy_m);
        ok=plan(sx_m,sy_m,gx_m,gy_m,false);
    }
    key=W4Port_Lock();
    if(!need_leg || w4_stop_pending || auto_return_trigger ||
       (w4_nav.state!=W4_PLANNING && w4_nav.state!=W4_TRACKING) ||
       w4_nav.cmd_id!=n->cmd_id || epoch!=version) { W4Port_Unlock(key); return; }
    if(!ok) {
        /* Never terminate with FAULT: wait & retry in background on new scans. */
        bool report=!waiting_for_route || now-wait_report_stamp>=1000U;
        waiting_for_route=true;
        if(w4_nav.state==W4_PLANNING || immediate_blocked) {
            route_ready=false;
            w4_nav.state=W4_PLANNING; w4_nav.fault=0;
        }
        W4Port_Unlock(key);
        if(report) {
            wait_report_stamp=now;
            W4Ack(n->cmd_id,"WAIT",plan_failure?plan_failure:"NO_ROUTE");
            if(plan_failure && !strcmp(plan_failure,"GOAL_BLOCKED")) report_goal_block(n,now);
        }
        return;
    }
    bool resumed=waiting_for_route;
    waiting_for_route=false;
    route_is_trail_fallback=used_trail;
    final_leg=true; immediate_blocked=false; blocked_streak=0;
    route_ready=true; need_leg=false; plan_stamp=now; ++route_number;
    W4Port_Unlock(key);
    char line[96];
    int len=snprintf(line,sizeof line,"D,%lu,MAZE_ROUTE,%lu,%u,%u\n",
        (unsigned long)now,(unsigned long)n->cmd_id,route_number,route_len);
    if(len>0 && len<(int)sizeof line) W4Telemetry_SubmitLine(line,(uint16_t)len);
    if(goal_clamped) {
        int clen=snprintf(line,sizeof line,"D,%lu,GOAL_CLAMPED,%lu,%ld,%ld,%ld,%ld\n",
            (unsigned long)now,(unsigned long)n->cmd_id,
            lroundf(n->target_x*1000.0f),lroundf(n->target_y*1000.0f),
            lroundf(clamped_goal_x*1000.0f),lroundf(clamped_goal_y*1000.0f));
        if(clen>0 && clen<(int)sizeof line) (void)W4Telemetry_SubmitLine(line,(uint16_t)clen);
    }
    publish_path_telemetry(now,n->cmd_id);
    last_path_tx=now;
    if(ack_pending) {
        W4Ack(n->cmd_id,"OK",returning_mode?"RETURN_ACCEPTED":"MAZE_ACCEPTED");
        ack_pending=false;
    } else if(resumed) {
        W4Ack(n->cmd_id,"OK",returning_mode?"RETURN_RESUMED":"MAZE_RESUMED");
    }
}
#endif
