#include "w4_maze.h"
#include "w4_rtos.h"
#include "w4_integration.h"
#include "planner_config.h"
#include "planner_algo.h"
extern char test_map[288];
#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
extern uint32_t test_ms;
extern char test_ack[96];
extern uint16_t test_left_count,test_right_count;
extern float test_heading,test_gyro;
extern float test_pwm_l,test_pwm_r;
extern bool test_imu_valid;

/* Link-time fault injection affects only this test binary. Real A* is used
   for every successful retry and all closed-loop scenarios. */
static unsigned planner_calls,forced_plan_failures;
int __real_astar_plan(ServerMap *,Point2D,Point2D,Point2D *,int,bool,Point2D *);
int __wrap_astar_plan(ServerMap *map,Point2D start,Point2D goal,
                      Point2D *previous,int count,bool returning,Point2D *out) {
    ++planner_calls;
    if(forced_plan_failures) { --forced_plan_failures; return 0; }
    return __real_astar_plan(map,start,goal,previous,count,returning,out);
}

static void send(const char *s) {
    while(*s) W4Bt_OnByteISR((uint8_t)*s++);
    W4Bt_Process();
}
static void scan(bool obstacle) {
    for(int deg=0;deg<360;deg+=3) {
        float rad=deg*W4_PI/180.0f;
        float d=1800.0f;
        /* Inject the weak return before a valid point in the same bin.
           A stronger return at the same distance must still map as a wall. */
        if(deg==0 || deg==180)
            W4Maze_Point((float)deg,330.0f,2,deg==0,test_ms);
        if(obstacle && cosf(rad)>0.0f && fabsf(tanf(rad))<0.67f)
            d=330.0f/cosf(rad);
        W4Maze_Point((float)deg,d,12,false,test_ms);
    }
    W4Path_Poll();
}
/* Four static walls in a square room, sampled using the current odometry.
   Encoder and gyro feedback below come from the physical-channel PWM outputs. */
static void room_scan(bool with_board) {
    for(int deg=0;deg<360;deg+=6) {
        float a=w4_nav.pose.theta_rad-deg*W4_PI/180.0f;
        float c=cosf(a),s=sinf(a);
        float dx=(copysignf(1.4f,c)-w4_nav.pose.x_m)/c;
        float dy=(copysignf(1.4f,s)-w4_nav.pose.y_m)/s;
        float distance=fminf(dx,dy);
        if(with_board && fabsf(s)>0.001f) {
            float board_distance=(0.55f-w4_nav.pose.y_m)/s;
            float contact_x=w4_nav.pose.x_m+board_distance*c;
            if(board_distance>0 && fabsf(contact_x)<=0.20f)
                distance=fminf(distance,board_distance);
        }
        W4Maze_Point((float)deg,1000*distance,12,deg==0,test_ms);
    }
    W4Path_Poll();
}
volatile unsigned maze_test_tick,maze_test_stage;
typedef struct { unsigned ticks; float x,y,clearance; unsigned state,fault,replans; } TestOutcome;
volatile TestOutcome maze_outcomes[6];

static void drive_room(bool with_board) {
    for(unsigned i=0;i<4;++i) room_scan(with_board);
    send(with_board?"MAZE,0,1.05\n":"MAZE,0,0.65\n");
    W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0,min_clearance=10;
    bool went_around=false;
    for(unsigned tick=0;tick<4000 && w4_nav.state!=W4_ARRIVED;++tick) {
        maze_test_tick=tick;
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(tick%20==0) room_scan(with_board);
        if(with_board) {
            float side=fmaxf(0,fabsf(w4_nav.pose.x_m)-0.20f);
            float ahead=w4_nav.pose.y_m-0.55f;
            min_clearance=fminf(min_clearance,hypotf(side,ahead));
            assert(hypotf(side,ahead)>=0.17f);
            if(fabsf(ahead)<0.10f && fabsf(w4_nav.pose.x_m)>=0.37f)
                went_around=true;
        }
        W4Path_Poll();
        assert(w4_nav.fault!=1); assert(w4_nav.fault!=5); assert(w4_nav.fault!=9); assert(w4_nav.fault!=10); assert(w4_nav.fault!=11); assert(w4_nav.state!=W4_FAULT);
    }
    float goal_y=with_board?1.05f:0.65f;
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m-goal_y)<0.08f);
    if(with_board) assert(went_around);
    assert(test_pwm_l==0 && test_pwm_r==0);
    maze_outcomes[with_board?1:0]=(TestOutcome){maze_test_tick,w4_nav.pose.x_m,w4_nav.pose.y_m,with_board?min_clearance:0,w4_nav.state,w4_nav.fault,0};
    if(with_board) return;
    /* NoeticMaze-style resilience: delayed LiDAR scans must NOT trigger FAULT 9. */
    send("MAZE,0,0.9\n"); W4Path_Poll(); W4Path_Poll();
    for(unsigned t=0;t<50;++t) { test_ms+=10; W4Control_Step(test_ms); W4Path_Poll(); }
    assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    assert(w4_nav.state==W4_STOPPED && test_pwm_l==0 && test_pwm_r==0);
}

static void reset_run(void) {
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    test_gyro=0;
    send("RESET\n"); W4Control_Step(test_ms); W4Path_Poll();
}
static void test_route_contract(void) {
    reset_run(); scan(false); scan(false);
    send("MAZE,0,0.8\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_RouteCount()>2);
    assert(W4Maze_FinalLeg());
    W4Waypoint unused;
    assert(osMessageQueueGet(Q_Path,&unused,0,0)!=osOK);
    unsigned id=w4_nav.cmd_id;
    test_ms+=10; W4Control_Step(test_ms);
    send("GOTO,1,1\n");
    assert(strstr(test_ack,"BUSY,NAV_ACTIVE") && w4_nav.cmd_id==id);
    /* Crossing intermediate points must keep the full route active. */
    for(unsigned i=1;i<=6;++i) {
        w4_nav.pose.y_m=0.1f*i;
        test_ms+=10; W4Control_Step(test_ms);
        assert(w4_nav.state==W4_TRACKING);
    }
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    assert(w4_nav.state==W4_STOPPED && test_pwm_l==0 && test_pwm_r==0);
}
static void test_goal_xy_only(void) {
    reset_run(); scan(false); scan(false);
    send("MAZE,0,0.3\n"); W4Path_Poll(); W4Path_Poll();
    test_ms+=10; W4Control_Step(test_ms);
    w4_nav.pose.y_m=0.29f;
    test_heading=0.25f;
    for(unsigned tick=0;tick<23;++tick) {
        test_ms+=10; W4Control_Step(test_ms);
        assert(test_pwm_l==0 && test_pwm_r==0);
    }
    assert(w4_nav.state==W4_ARRIVED);
}
/* Ray-cast two poles or alternating maze walls; integrate unequal loaded
   wheel responses using the unchanged production motor controller. */
typedef struct { float ax,ay,bx,by; } TestWall;
static const TestWall maze_walls[]={{-1.2f,0.50f,0.10f,0.50f},{-0.10f,1.10f,1.2f,1.10f}};
static float wall_clearance(float x,float y,TestWall b) {
    float vx=b.bx-b.ax,vy=b.by-b.ay;
    float t=fmaxf(0,fminf(1,((x-b.ax)*vx+(y-b.ay)*vy)/(vx*vx+vy*vy)));
    return hypotf(x-b.ax-t*vx,y-b.ay-t*vy);
}
static void course_scan(unsigned course,bool obstacles) {
    float x=w4_nav.pose.x_m,y=w4_nav.pose.y_m;
    for(int deg=0;deg<360;deg+=3) {
        float angle=w4_nav.pose.theta_rad-deg*W4_PI/180;
        float c=cosf(angle),d=sinf(angle);
        float distance=fminf((copysignf(1.8f,c)-x)/c,(copysignf(2.1f,d)-y)/d);
        if(obstacles) for(unsigned i=0;i<2;++i) {
            if(course==1) {
                float cx=i?0.06f:-0.06f,cy=i?1.10f:0.50f;
                float vx=cx-x,vy=cy-y,along=vx*c+vy*d;
                float disc=0.06f*0.06f-(vx*vx+vy*vy-along*along);
                if(disc>=0 && along>0) distance=fminf(distance,along-sqrtf(disc));
            } else {
                TestWall b=maze_walls[i];
                if(fabsf(d)>0.0001f) {
                    float t=(b.ay-y)/d,hx=x+t*c;
                    if(t>0 && hx>=b.ax && hx<=b.bx) distance=fminf(distance,t);
                }
            }
        }
        W4Maze_Point((float)deg,1000*distance,12,deg==0,test_ms);
    }
    W4Path_Poll();
}
static void drive_course(unsigned course,bool dynamic) {
    reset_run();
    for(unsigned i=0;i<4;++i) course_scan(course,!dynamic);
    send("MAZE,0,1.65\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0,min_distance=10;
    unsigned replans=0,previous_state=W4_PLANNING;
    for(unsigned tick=0;tick<11000 && w4_nav.state!=W4_ARRIVED;++tick) {
        maze_test_tick=tick;
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10; W4Control_Step(test_ms);
        if(tick%20==0) course_scan(course,!dynamic||tick>=20);
        if(!dynamic||tick>=20) for(unsigned i=0;i<2;++i) {
            float distance=course==1?
                hypotf(w4_nav.pose.x_m-(i?0.06f:-0.06f),w4_nav.pose.y_m-(i?1.10f:0.50f))-0.06f:
                wall_clearance(w4_nav.pose.x_m,w4_nav.pose.y_m,maze_walls[i]);
            min_distance=fminf(distance,min_distance);
            assert(distance>=0.17f);
        }
        W4Path_Poll();
        if(previous_state==W4_TRACKING && w4_nav.state==W4_PLANNING) ++replans;
        previous_state=w4_nav.state;
        assert(w4_nav.fault!=5); assert(w4_nav.fault!=9); assert(w4_nav.fault!=10); assert(w4_nav.fault!=11);
        assert(w4_nav.state!=W4_FAULT);
    }
    assert(w4_nav.state==W4_ARRIVED);
    assert(hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m-1.65f)<0.08f);
    assert(test_pwm_l==0 && test_pwm_r==0);
    if(dynamic) assert(replans>0 || W4Maze_RouteCount()>=2);
    maze_outcomes[dynamic?4:course+1]=(TestOutcome){maze_test_tick,w4_nav.pose.x_m,w4_nav.pose.y_m,min_distance,w4_nav.state,w4_nav.fault,replans};
}
static void test_return_to_start(void) {
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    send("MAZE,0,1.05\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    for(unsigned tick=0;tick<4000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        /* Simulate a brief 250ms IMU dropout mid-run: dual encoders must keep going without FAULT 1. */
        test_imu_valid=!(tick>=120 && tick<145);
        W4Control_Step(test_ms);
        if(tick%20==0) room_scan(true);
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    test_imu_valid=true;
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m-1.05f)<0.08f);
    assert(W4Maze_TrailCount()>=5);
    /* Now issue RETURN and verify the robot navigates back to (0,0) along the explored corridor. */
    send("RETURN\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"RETURN_ACCEPTED"));
    for(unsigned tick=0;tick<5000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(tick%20==0) room_scan(true);
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    assert(w4_nav.state==W4_ARRIVED);
    assert(hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m)<0.08f);
    assert(test_pwm_l==0 && test_pwm_r==0);
}
static void test_planner_edges(void) {
    reset_run(); scan(false); scan(false);
    /* Same-cell endpoints must retain the exact goal, not replace it with start. */
    send("MAZE,0.01,0.04\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    test_ms+=10; W4Control_Step(test_ms);
    for(unsigned i=0;i<22;++i) { test_ms+=10; W4Control_Step(test_ms); }
    assert(w4_nav.state==W4_ARRIVED);
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    /* Goal directly on a thin board with open approach space clamps safely instead of stalling forever. */
    send("MAZE,0,0.55\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_GoalClamped());
    assert(W4Maze_RouteCount()>=2);
    /* Transient IMU dropout must NOT trigger FAULT 1 in MAZE mode (dual encoders continue). */
    reset_run(); scan(false); scan(false);
    send("MAZE,0,0.8\n"); W4Path_Poll(); W4Path_Poll();
    test_ms+=10; W4Control_Step(test_ms);
    test_imu_valid=false;
    for(unsigned i=0;i<10;++i) { test_ms+=10; W4Control_Step(test_ms); }
    assert(w4_nav.state==W4_TRACKING && w4_nav.fault==0);
    test_imu_valid=true;
    /* RETURN can preempt an active MAZE cleanly. */
    send("RETURN\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"RETURN_ACCEPTED") && W4Maze_Returning());
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    assert(w4_nav.state==W4_STOPPED && test_pwm_l==0 && test_pwm_r==0);
}


static char mapped_cell(unsigned wanted_row,unsigned wanted_col) {
    for(unsigned i=0;i<2*MAX_GRID_SIZE+1;++i) {
        test_ms+=100; W4Control_Step(test_ms); W4Path_Poll();
        unsigned long version,age; unsigned row,res,center;
        long dx,dy; char cells[MAX_GRID_SIZE+1];
        int n=sscanf(test_map,"M,%lu,%u,%ld,%ld,%u,%u,%lu,%213s",
                     &version,&row,&dx,&dy,&res,&center,&age,cells);
        assert(n==8 && res==50 && center==MAX_GRID_SIZE/2);
        if(row==wanted_row) return cells[wanted_col];
    }
    assert(0); return '?';
}
static void open_scan(void) {
    for(int angle=0;angle<360;angle+=3)
        W4Maze_Point((float)angle,6500,12,angle==0,test_ms);
    W4Path_Poll();
}
static void test_persistent_walls(void) {
    reset_run();
    for(unsigned i=0;i<5;++i) { test_ms+=100; W4Control_Step(test_ms); scan(true); }
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='#');
    /* 1-2 transient pass-through scans must NOT erase a confirmed wall;
       >=3 sustained pass-through scans MUST erode ghost '#' layers back to '.'
       so drifted walls never thicken into multi-cell slabs. */
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); scan(true); }
    for(unsigned i=0;i<2;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='#');
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); scan(true); }
    for(unsigned i=0;i<5;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='.');
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
    /* Occluded walls behind a closer obstacle (rays stop at +3 and never pass
       through +18) and walls during IMU dropout must remain '#' permanently. */
    for(unsigned i=0;i<20;++i) { test_ms+=100; W4Control_Step(test_ms); scan(true); }
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
    assert(!W4Maze_Fresh(test_ms)); // Cached telemetry must not refresh scans.
    test_imu_valid=false; test_ms+=10; W4Control_Step(test_ms);
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
    assert(test_pwm_l==0 && test_pwm_r==0);
    test_imu_valid=true; reset_run();
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='?');
    /* Stationary ZUPT: residual gyro bias (<1.2 deg/s) with zero wheel counts
       must not rotate pose or thicken far walls while parked. */
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    float parked_theta=w4_nav.pose.theta_rad;
    test_gyro=0.01f; /* ~0.57 deg/s thermal bias */
    for(unsigned i=0;i<300;++i) {
        test_heading=W4Wrap(test_heading+0.01f*test_gyro);
        test_ms+=10; W4Control_Step(test_ms);
        if(i%10==0) scan(false);
    }
    test_gyro=0.0f;
    assert(fabsf(W4Wrap(w4_nav.pose.theta_rad-parked_theta))<0.001f);
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
    assert(mapped_cell(MAX_GRID_SIZE/2+35,MAX_GRID_SIZE/2)=='.');
    assert(mapped_cell(MAX_GRID_SIZE/2+37,MAX_GRID_SIZE/2)!='#');
    /* Far-range (>1 m, here 1.8 m) hits must also require 3 consecutive scans
       instead of freezing permanently on a single scan. */
    reset_run();
    for(unsigned i=0;i<3;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)!='#');
    /* Two far hits followed by a clear scan must reset the confirmation streak. */
    reset_run();
    for(unsigned i=0;i<2;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    for(unsigned i=0;i<2;++i) { test_ms+=100; W4Control_Step(test_ms); open_scan(); }
    for(unsigned i=0;i<3;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)!='#');
    /* Three consecutive far-range hits confirm the wall as '#'. */
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
}
static void wait_with_scans(unsigned ticks) {
    for(unsigned i=0;i<ticks;++i) {
        test_ms+=10; W4Control_Step(test_ms);
        if(i%10==0) open_scan();
        W4Path_Poll();
        assert(w4_nav.state==W4_PLANNING && w4_nav.fault==0);
        assert(test_pwm_l==0 && test_pwm_r==0);
    }
}
static void begin_waiting(void) {
    forced_plan_failures=100;
    reset_run(); open_scan(); open_scan();
    send("MAZE,0,1.05\n"); W4Path_Poll(); W4Path_Poll();
    assert(w4_nav.state==W4_PLANNING && strstr(test_ack,",WAIT,"));
}
static void test_retry_contract(void) {
    begin_waiting();
    unsigned id=w4_nav.cmd_id,calls=planner_calls;
    /* A repeated poll and even a new scan inside 300 ms do not spin A*. */
    for(unsigned i=0;i<20;++i) {
        test_ms+=10; W4Control_Step(test_ms); open_scan(); W4Path_Poll();
    }
    assert(planner_calls==calls);
    wait_with_scans(260); /* exceeds the old two-second path-delivery timeout */
    assert(planner_calls>=calls+9 && planner_calls<=calls+10);
    assert(w4_nav.cmd_id==id && w4_nav.target_y==1.05f);
    forced_plan_failures=0;
    for(unsigned i=0;i<35 && w4_nav.state!=W4_TRACKING;++i) {
        test_ms+=10; W4Control_Step(test_ms); open_scan(); W4Path_Poll();
    }
    assert(w4_nav.state==W4_TRACKING && w4_nav.cmd_id==id);
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_RouteCount()>=2);
    /* A newly observed wall triggers background replanning, and recovery resumes seamlessly. */
    forced_plan_failures=100;
    for(unsigned i=0;i<60;++i) {
        test_ms+=10; W4Control_Step(test_ms);
        if(i%10==0) room_scan(true);
        W4Path_Poll();
    }
    assert(strstr(test_ack,",WAIT,"));
    forced_plan_failures=0;
    for(unsigned i=0;i<40 && !strstr(test_ack,"MAZE_RESUMED");++i) {
        test_ms+=10; W4Control_Step(test_ms);
        if(i%10==0) room_scan(true);
        W4Path_Poll();
    }
    assert(w4_nav.state==W4_TRACKING);
    assert(strstr(test_ack,"MAZE_RESUMED") && w4_nav.cmd_id==id);

    begin_waiting(); calls=planner_calls;
    /* No new scan: no redundant search AND no FAULT 9 termination. */
    for(unsigned i=0;i<46;++i) { test_ms+=10; W4Control_Step(test_ms); W4Path_Poll(); }
    assert(planner_calls==calls);
    assert(w4_nav.state==W4_PLANNING && w4_nav.fault==0);
    assert(test_pwm_l==0 && test_pwm_r==0);
    /* STOP always halts immediately even while waiting. */
    begin_waiting(); send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    forced_plan_failures=0;
    for(unsigned i=0;i<40;++i) { test_ms+=10; W4Control_Step(test_ms); open_scan(); }
    assert(w4_nav.state==W4_STOPPED && test_pwm_l==0 && test_pwm_r==0);
}

static void corridor_scan(void) {
    float x=w4_nav.pose.x_m,y=w4_nav.pose.y_m;
    for(int deg=0;deg<360;deg+=3) {
        float a=w4_nav.pose.theta_rad-deg*W4_PI/180.0f;
        float c=cosf(a),s=sinf(a);
        float distance=fminf((copysignf(1.8f,c)-x)/c,(copysignf(1.8f,s)-y)/s);
        /* Two parallel walls at x = +/-0.22 m (grid col CENTER+/-2, 40 cm center spacing)
           along y in [0.15, 0.75] m plus full-width side walls at y=0.45 m for |x|>=0.22 m,
           forcing the route strictly through the narrow corridor. */
        if(fabsf(c)>0.0001f) {
            for(int side=-1;side<=1;side+=2) {
                float wx=side*0.22f;
                float t=(wx-x)/c;
                float hy=y+t*s;
                if(t>0 && hy>=0.15f && hy<=0.75f) distance=fminf(distance,t);
            }
        }
        if(fabsf(s)>0.0001f) {
            float t=(0.45f-y)/s;
            float hx=x+t*c;
            if(t>0 && fabsf(hx)>=0.22f) distance=fminf(distance,t);
        }
        W4Maze_Point((float)deg,1000.0f*distance,12,deg==0,test_ms);
    }
    W4Path_Poll();
}
static void test_narrow_and_near_wall(void) {
    /* 1. Targets 16 cm (y=0.39) and 20 cm (y=0.35) from confirmed board wall
       (y=0.55 -> cell CENTER+6; targets -> cell CENTER+4, 2 cells away) must
       plan cleanly, while 9 cm away (y=0.46 -> cell CENTER+5, 1 cell away)
       stays GOAL_BLOCKED. */
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    send("MAZE,0,0.39\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_RouteCount()>=2);
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    send("MAZE,0,0.35\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_RouteCount()>=2);
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    /* 9 cm from wall (y=0.46) clamps safely to an approach-side point >= 15 cm clear. */
    send("MAZE,0,0.46\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_GoalClamped());
    assert(W4Maze_RouteCount()>=2);
    /* 2. Narrow corridor (walls at x=+/-0.22 m, grid cols CENTER+/-2):
       must plan, avoid false inflation block, and traverse cleanly to (0,0.95). */
    reset_run();
    for(unsigned i=0;i<4;++i) corridor_scan();
    send("MAZE,0,0.95\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    assert(W4Maze_RouteCount()>=2);
    assert(!W4Maze_ImmediateBlocked());
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    for(unsigned tick=0;tick<3500 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(tick%20==0) corridor_scan();
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
        if(w4_nav.pose.y_m>=0.15f && w4_nav.pose.y_m<=0.75f)
            assert(fabsf(w4_nav.pose.x_m)<0.12f);
    }
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m-0.95f)<0.08f);
    assert(test_pwm_l==0 && test_pwm_r==0);
}
static void test_goal_ghost_recovery(void) {
    reset_run();
    for(unsigned i=0;i<5;++i) { test_ms+=100; W4Control_Step(test_ms); room_scan(true); }
    send("MAZE,0,0.55\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED") && W4Maze_GoalClamped());
    unsigned id=w4_nav.cmd_id;
    test_ms+=10; W4Control_Step(test_ms);
    assert(w4_nav.state==W4_TRACKING && w4_nav.target_x==0 && w4_nav.target_y==0.55f);
    /* Once clear scans erode the ghost wall, background replanning upgrades back
       to the exact original goal without clamping. */
    for(unsigned i=0;i<12 && W4Maze_GoalClamped();++i) {
        test_ms+=100; W4Control_Step(test_ms); room_scan(false); W4Path_Poll();
    }
    assert(!W4Maze_GoalClamped());
    assert(w4_nav.state==W4_TRACKING && w4_nav.cmd_id==id);
    assert(w4_nav.target_x==0 && w4_nav.target_y==0.55f && w4_nav.fault==0);
    reset_run();
}
/* A far wall shifted by exactly one 5 cm cell used to retain its foreground
   layer forever: trace() excluded the entire final neighbour of a far hit. */
static void far_plane_scan(float distance) {
    for(int deg=0;deg<360;deg+=3) {
        float a=deg*W4_PI/180.0f;
        float d=cosf(a)>0.3f?distance/cosf(a):6.5f;
        W4Maze_Point((float)deg,d*1000,12,deg==0,test_ms);
    }
    W4Path_Poll();
}
static void test_adjacent_far_ghost(void) {
    reset_run();
    for(unsigned i=0;i<5;++i) { test_ms+=100; W4Control_Step(test_ms); far_plane_scan(1.75f); }
    assert(mapped_cell(MAX_GRID_SIZE/2+35,MAX_GRID_SIZE/2)=='#');
    for(unsigned i=0;i<8;++i) { test_ms+=100; W4Control_Step(test_ms); far_plane_scan(1.80f); }
    assert(mapped_cell(MAX_GRID_SIZE/2+35,MAX_GRID_SIZE/2)=='.');
    assert(mapped_cell(MAX_GRID_SIZE/2+36,MAX_GRID_SIZE/2)=='#');
    /* Non-consecutive pass-through (interrupted by an occluded/missed-beam scan)
       must NOT reset ghost erosion back to full strength. */
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); scan(true); }
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='#');
    /* 1 pass-through (6->5), then a scan missing bin 0 (must stay 5, not reset to 6),
       then 2 more pass-throughs (5->4->1) must clear the ghost cell. */
    test_ms+=100; W4Control_Step(test_ms); scan(false);
    for(int deg=3;deg<360;deg+=3)
        W4Maze_Point((float)deg,1800.0f,12,deg==3,test_ms);
    W4Path_Poll();
    for(unsigned i=0;i<2;++i) { test_ms+=100; W4Control_Step(test_ms); scan(false); }
    assert(mapped_cell(MAX_GRID_SIZE/2+7,MAX_GRID_SIZE/2)=='.');
    reset_run();
}
static void test_five_metre_targets(void) {
    const char *goals[]={"MAZE,0,5\n","MAZE,5,0\n","MAZE,-5,0\n","MAZE,0,-5\n",
                         "MAZE,5,5\n","MAZE,-5,5\n","MAZE,5,-5\n","MAZE,-5,-5\n"};
    W4Command c;
    assert(W4ParseCommand("MAZE,5,-5",&c) && c.x_m==5 && c.y_m==-5);
    assert(W4ParseCommand("RETURN",&c) && c.type==W4_CMD_RETURN && c.x_m==0 && c.y_m==0);
    assert(!W4ParseCommand("MAZE,5.01,0",&c));
    assert(!W4ParseCommand("MAZE,0,-5.01",&c));
    for(unsigned i=0;i<sizeof goals/sizeof goals[0];++i) {
        reset_run(); open_scan(); open_scan();
        send(goals[i]); W4Path_Poll(); W4Path_Poll();
        assert(strstr(test_ack,"MAZE_ACCEPTED"));
        assert(W4Maze_RouteCount()>=2);
        uint32_t seq=0;
        assert(W4Maze_LoadRoute(w4_nav.cmd_id,&w4_nav.pose,false,&seq));
    }
    reset_run();
}

/* Stage 16: Simulated left-tire snag triggers brake -> backoff (10 cm) ->
   temporary bump obstacle stamp -> replan around the snag -> arrive safely. */
static void test_bump_stall_backoff_replan(void) {
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(false);
    send("MAZE,0,1.00\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    bool snagged=false, backed_up=false;
    float peak_y_before_back=0.0f;
    for(unsigned tick=0;tick<5000 && w4_nav.state!=W4_ARRIVED;++tick) {
        maze_test_tick=tick;
        /* Invisible low lip snags the left tire on forward push inside a small patch. */
        bool hit_lip=(w4_nav.pose.y_m>=0.34f && w4_nav.pose.y_m<=0.44f &&
                      w4_nav.pose.x_m>=-0.06f && w4_nav.pose.x_m<=0.06f &&
                      test_pwm_r<0.0f); /* rear-forward: physical right = logical left forward is negative PWM */
        if(hit_lip) {
            snagged=true;
            if(w4_nav.pose.y_m>peak_y_before_back) peak_y_before_back=w4_nav.pose.y_m;
            vl=0.0f; /* logical left (= physical right, test_pwm_r) stalled! */
            vr=0.0f; /* chassis pinned against snag */
        } else {
            vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
            vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        }
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(snagged && peak_y_before_back-w4_nav.pose.y_m>=0.07f) backed_up=true;
        if(tick%20==0) room_scan(false);
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    assert(snagged && backed_up);
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m,w4_nav.pose.y_m-1.00f)<0.08f);
    assert(test_pwm_l==0 && test_pwm_r==0);
    reset_run();
}

/* Stage 17: Close rear wall (< 16 cm) must prevent reversing into the wall during recovery. */
static void close_rear_scan(void) {
    float y=w4_nav.pose.y_m;
    for(int deg=0;deg<360;deg+=3) {
        float a=w4_nav.pose.theta_rad-deg*W4_PI/180.0f;
        float s=sinf(a);
        float d=1.5f;
        /* Solid wall just 12 cm behind y = 0.0 (at y = -0.12 m). */
        if(s<-0.001f) {
            float t=(-0.12f-y)/s;
            if(t>0.05f) d=fminf(d,t);
        }
        W4Maze_Point((float)deg,1000.0f*d,12,deg==0,test_ms);
    }
    W4Path_Poll();
}
static void test_rear_wall_blocks_backoff(void) {
    reset_run();
    for(unsigned i=0;i<4;++i) { test_ms+=100; W4Control_Step(test_ms); close_rear_scan(); }
    send("MAZE,0,0.80\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    float min_y=0.0f;
    bool recovered=false;
    for(unsigned tick=0;tick<220;++tick) {
        /* Jam both wheels for first 70 ticks (0.7 s) while rear wall is only 12 cm behind. */
        if(tick<70) {
            vl=0.0f; vr=0.0f;
        } else {
            vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
            vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        }
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(w4_nav.pose.y_m<min_y) min_y=w4_nav.pose.y_m;
        if(tick%10==0) close_rear_scan();
        W4Path_Poll();
        if(tick>70 && fabsf(W4Wrap(w4_nav.pose.theta_rad-W4_PI/2))>0.03f) recovered=true;
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    /* Must NOT have backed into the rear wall at y = -0.12 m. */
    assert(min_y>-0.03f);
    assert(recovered);
    reset_run();
}

/* Stage 18: Repeated unrecoverable jams latch WAIT,STUCK_LIMIT and yield to STOP. */
static void test_stuck_limit_and_stop(void) {
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(false);
    send("MAZE,0,0.90\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED"));
    bool hit_limit=false;
    for(unsigned tick=0;tick<1500 && !hit_limit;++tick) {
        /* Wheels permanently locked: encoders never move. */
        test_ms+=10;
        W4Control_Step(test_ms);
        if(tick%20==0) room_scan(false);
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
        if(strstr(test_ack,"WAIT,STUCK_LIMIT")) hit_limit=true;
    }
    assert(hit_limit);
    assert(w4_nav.state==W4_PLANNING && test_pwm_l==0 && test_pwm_r==0);
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    assert(w4_nav.state==W4_STOPPED && test_pwm_l==0 && test_pwm_r==0);
    reset_run();
}

/* Stage 19: Goal inside/near wall clamps to nearest safe approach point and arrives cleanly;
   deeply walled-off goal (> 35 cm inside obstacles) still reports WAIT,GOAL_BLOCKED. */
static void test_goal_clamping_closed_loop(void) {
    reset_run();
    for(unsigned i=0;i<4;++i) room_scan(true);
    send("MAZE,0,0.55\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED") && W4Maze_GoalClamped());
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    for(unsigned tick=0;tick<3000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10;
        W4Control_Step(test_ms);
        if(tick%20==0) room_scan(true);
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
        /* Must keep safe clearance from the board at y = 0.55 m. */
        float side=fmaxf(0,fabsf(w4_nav.pose.x_m)-0.20f);
        float ahead=0.55f-w4_nav.pose.y_m;
        assert(hypotf(side,ahead)>=0.15f);
    }
    assert(w4_nav.state==W4_ARRIVED);
    assert(w4_nav.pose.y_m>=0.25f && w4_nav.pose.y_m<=0.42f);
    assert(test_pwm_l==0 && test_pwm_r==0);
    /* Deeply blocked goal: closed 28x28 cm box around origin so no reachable safe
       cell (>= 15 cm clearance) exists inside or across the walls -> WAIT,GOAL_BLOCKED. */
    reset_run();
    for(unsigned i=0;i<4;++i) {
        for(int deg=0;deg<360;deg+=3) {
            float a=w4_nav.pose.theta_rad-deg*W4_PI/180.0f;
            float c=cosf(a),s=sinf(a);
            float d=fminf(fabsf(c)>0.001f?0.14f/fabsf(c):10.0f,
                          fabsf(s)>0.001f?0.14f/fabsf(s):10.0f);
            W4Maze_Point((float)deg,1000.0f*d,12,deg==0,test_ms);
        }
        test_ms+=100; W4Control_Step(test_ms); W4Path_Poll();
    }
    send("MAZE,0,0.14\n"); W4Path_Poll(); W4Path_Poll();
    assert(w4_nav.state==W4_PLANNING && w4_nav.fault==0);
    assert(strstr(test_ack,"WAIT,GOAL_BLOCKED"));
    assert(test_pwm_l==0 && test_pwm_r==0);
    reset_run();
}

/* Stage 20: 3-DOF point-to-line ICP estimates and compensates accumulated yaw
   drift as the robot moves through a room, keeping walls sharp instead of slanted. */
static void test_icp_3dof_yaw_correction(void) {
    reset_run();
    /* Establish initial room reference at true pose (0, 0, pi/2). */
    for(unsigned i=0;i<2;++i) {
        for(int deg=0;deg<360;deg+=3) {
            float a=W4_PI/2.0f-deg*W4_PI/180.0f;
            float c=cosf(a),s=sinf(a);
            float d=fminf(fabsf(c)>0.001f?(copysignf(1.2f,c))/c:10.0f,
                          fabsf(s)>0.001f?(copysignf(1.2f,s))/s:10.0f);
            W4Maze_Point((float)deg,1000.0f*d,12,deg==0,test_ms);
        }
        test_ms+=100; W4Path_Poll();
    }
    /* Move robot forward 8 cm in steps while injecting +0.06 rad (~3.4 deg) odom yaw bias.
       Physical room walls stay fixed; lidar sees true room, odom claims theta = pi/2 + bias. */
    for(unsigned step=1;step<=5;++step) {
        float true_y=0.015f*(float)step;
        float yaw_err=0.012f*(float)step; /* grows to +0.060 rad */
        w4_nav.pose.x_m=0.0f;
        w4_nav.pose.y_m=true_y;
        w4_nav.pose.theta_rad=W4Wrap(W4_PI/2.0f+yaw_err);
        w4_nav.pose.stamp_ms=test_ms;
        for(int deg=0;deg<360;deg+=3) {
            /* True robot heading is still pi/2; lidar scans the fixed 2.4x2.4 m room. */
            float a=W4_PI/2.0f-deg*W4_PI/180.0f;
            float c=cosf(a),s=sinf(a);
            float dx=fabsf(c)>0.001f?(copysignf(1.2f,c))/c:10.0f;
            float dy=fabsf(s)>0.001f?(copysignf(1.2f,s)-true_y)/s:10.0f;
            float d=fminf(dx,dy);
            W4Maze_Point((float)deg,1000.0f*d,12,deg==0,test_ms);
        }
        test_ms+=100; W4Path_Poll();
    }
    /* 3-DOF ICP must rotate map<-odom negatively to cancel the +0.06 rad odom yaw bias. */
    float icp_th=W4Maze_IcpThetaRad();
    assert(icp_th<-0.025f && icp_th>-0.085f);
    reset_run();
    assert(fabsf(W4Maze_IcpThetaRad())<1e-6f);
}

/* Stage 21: Speed-adaptive lookahead and upcoming-corner preview deceleration. */
static void test_speed_adaptive_tracking(void) {
    reset_run();
    /* L-shaped path: straight +Y for 1.0 m, then sharp 90 deg right turn (+X). */
    Point2D lpath[41];
    unsigned n=0;
    for(unsigned i=0;i<=20;++i) lpath[n++]=(Point2D){0.0f,0.05f*(float)i};
    for(unsigned i=1;i<=20;++i) lpath[n++]=(Point2D){0.05f*(float)i,1.0f};
    W4Pose p={test_ms,0.0f,0.05f,W4_PI/2.0f,1};
    W4Noetic_Load(lpath,n,&p);
    /* Far from the corner on a straight leg at 0.35 m/s: lookahead scales > 0.25 m
       and commanded speed ramps above 0.24 m/s. */
    W4NoeticCommand cmd={0};
    for(unsigned i=0;i<80;++i) {
        cmd=W4Noetic_Step(&p,0.35f,0.01f);
        assert(cmd.valid);
    }
    assert(cmd.lookahead.y - p.y_m >= 0.24f);
    assert(cmd.v >= 0.28f);
    /* Approach within 0.25 m of the 90 deg corner: curvature preview must proactively
       slow linear speed down toward ~0.18 m/s BEFORE heading error spikes. */
    p.y_m=0.80f;
    for(unsigned i=0;i<60;++i) {
        cmd=W4Noetic_Step(&p,0.35f,0.01f);
        assert(cmd.valid);
    }
    assert(cmd.v <= 0.21f);
    reset_run();
}

/* Stage 22: Standard 5x5 START (4 orthogonal headings) + planner-only implicit [0,3.5] bounds
   (must block out-of-maze routes while NEVER writing '#' boundary walls to telemetry). */
static void test_start_headings_and_hidden_bounds(void) {
    reset_run();
    assert(!W4Maze_HasBounds());
    const struct { const char *cmd; float x,y,th; } cases[]={
        {"START,0,1,N\n",0.35f,1.05f,W4_PI/2.0f},
        {"START,4,0,E\n",3.15f,0.35f,0.0f},
        {"START,2,3,S\n",1.75f,2.45f,-W4_PI/2.0f},
        {"START,4,4,W\n",3.15f,3.15f,W4_PI},
    };
    for(unsigned i=0;i<sizeof cases/sizeof cases[0];++i) {
        send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
        test_ack[0]=0;
        send(cases[i].cmd);
        assert(strstr(test_ack,"START_PENDING"));
        test_ms+=10; W4Control_Step(test_ms); W4Path_Poll();
        assert(W4Maze_HasBounds());
        assert(fabsf(w4_nav.pose.x_m-cases[i].x)<0.002f);
        assert(fabsf(w4_nav.pose.y_m-cases[i].y)<0.002f);
        assert(fabsf(W4Wrap(w4_nav.pose.theta_rad-cases[i].th))<0.01f);
        float hx=0,hy=0; W4Maze_GetHome(&hx,&hy);
        assert(fabsf(hx-cases[i].x)<0.002f && fabsf(hy-cases[i].y)<0.002f);
    }
    /* Reject invalid START cell or heading. */
    test_ack[0]=0; send("START,5,0,N\n"); assert(strstr(test_ack,"BAD_START"));
    test_ack[0]=0; send("START,0,1,NE\n"); assert(strstr(test_ack,"BAD_START"));
    /* Start at (0,1) facing North: with NO LiDAR walls yet, emitted M rows must have ZERO '#'. */
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    send("START,0,1,N\n"); test_ms+=10; W4Control_Step(test_ms);
    test_map[0]=0;
    for(unsigned i=0;i<8;++i) {
        test_ms+=120; W4Path_Poll();
        if(test_map[0]=='M') assert(strchr(test_map,'#')==NULL);
    }
    /* Target outside [0,3.5] must be rejected by implicit bounds (MAP_BOUNDS). */
    test_ack[0]=0;
    send("MAZE,-0.35,1.05\n");
    for(unsigned i=0;i<6;++i) { test_ms+=100; W4Path_Poll(); }
    assert(strstr(test_ack,"MAP_BOUNDS"));
    /* Target inside [0,3.5] succeeds without routing outside [0,3.5]. */
    send("STOP\n"); W4Control_Step(test_ms); W4Path_Poll();
    test_ack[0]=0;
    send("MAZE,0.35,2.45\n");
    for(unsigned i=0;i<6;++i) { test_ms+=100; W4Path_Poll(); }
    assert(strstr(test_ack,"MAZE_ACCEPTED") && W4Maze_RouteCount()>=2);
    /* Ordinary RESET clears bounds and returns home to (0,0). */
    reset_run();
    assert(!W4Maze_HasBounds());
    float hx=1,hy=1; W4Maze_GetHome(&hx,&hy);
    assert(fabsf(hx)<1e-5f && fabsf(hy)<1e-5f);
}

/* Helper scan inside the 3.5x3.5 m outer maze box for stages 23-24. */
static void standard_box_scan(void) {
    for(int deg=0;deg<360;deg+=6) {
        float a=w4_nav.pose.theta_rad-deg*W4_PI/180.0f;
        float c=cosf(a), s=sinf(a);
        float dx=fabsf(c)>0.001f?((c>0?3.5f:0.0f)-w4_nav.pose.x_m)/c:10.0f;
        float dy=fabsf(s)>0.001f?((s>0?3.5f:0.0f)-w4_nav.pose.y_m)/s:10.0f;
        float d=fminf(dx,dy);
        if(d>0.05f && d<6.0f) W4Maze_Point((float)deg,1000.0f*d,12,deg==0,test_ms);
    }
    W4Path_Poll();
}

/* Stage 23: Manual MAZE (auto-return OFF) + RETURN goes back to non-zero START (0,1). */
static void test_return_to_non_zero_start(void) {
    reset_run();
    send("START,0,1,E\n");
    test_ms+=10; W4Control_Step(test_ms); W4Path_Poll();
    for(unsigned i=0;i<4;++i) { test_ms+=100; standard_box_scan(); }
    test_ack[0]=0;
    send("MAZE,1.05,1.05\n");
    W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED") && !W4Maze_AutoReturnPending());
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    for(unsigned tick=0;tick<3000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10; W4Control_Step(test_ms);
        if(tick%20==0) standard_box_scan();
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m-1.05f,w4_nav.pose.y_m-1.05f)<0.08f);
    /* Manual RETURN must target Start (0.35, 1.05), NOT (0, 0). */
    test_ack[0]=0;
    send("RETURN\n");
    W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"RETURN_ACCEPTED"));
    assert(fabsf(w4_nav.target_x-0.35f)<0.01f && fabsf(w4_nav.target_y-1.05f)<0.01f);
    for(unsigned tick=0;tick<3000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10; W4Control_Step(test_ms);
        if(tick%20==0) standard_box_scan();
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m-0.35f,w4_nav.pose.y_m-1.05f)<0.08f);
    reset_run();
}

/* Stage 24: Autonomous Start -> Exit -> Start via ROUND without manual RETURN. */
static void test_auto_roundtrip_start_exit_start(void) {
    reset_run();
    send("START,0,1,N\n");
    test_ms+=10; W4Control_Step(test_ms); W4Path_Poll();
    for(unsigned i=0;i<4;++i) { test_ms+=100; standard_box_scan(); }
    test_ack[0]=0;
    send("ROUND,0.35,1.75\n");
    W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED") && W4Maze_AutoReturnPending());
    float counts_l=test_left_count,counts_r=test_right_count,vl=0,vr=0;
    bool saw_auto_return=false, reached_exit_zone=false;
    for(unsigned tick=0;tick<6000 && w4_nav.state!=W4_ARRIVED;++tick) {
        vl+=0.08f*(copysignf(1.65f*fmaxf(0,fabsf(test_pwm_l)-0.08f),test_pwm_l)-vl);
        vr+=0.08f*(copysignf(1.34f*fmaxf(0,fabsf(test_pwm_r)-0.08f),test_pwm_r)-vr);
        counts_l+=vl*.01f*w4_config.cpr_r/(W4_PI*w4_config.diameter_r_m);
        counts_r+=vr*.01f*w4_config.cpr_l/(W4_PI*w4_config.diameter_l_m);
        test_left_count=(uint16_t)lroundf(counts_l); test_right_count=(uint16_t)lroundf(counts_r);
        test_gyro=(vr-vl)/w4_config.track_m; test_heading=W4Wrap(test_heading+.01f*test_gyro);
        test_ms+=10; W4Control_Step(test_ms);
        if(hypotf(w4_nav.pose.x_m-0.35f,w4_nav.pose.y_m-1.75f)<0.08f) reached_exit_zone=true;
        if(strstr(test_ack,"AUTO_RETURN_STARTED")) saw_auto_return=true;
        if(tick%20==0) standard_box_scan();
        W4Path_Poll();
        assert(w4_nav.state!=W4_FAULT && w4_nav.fault==0);
    }
    assert(reached_exit_zone && saw_auto_return);
    assert(w4_nav.state==W4_ARRIVED && hypotf(w4_nav.pose.x_m-0.35f,w4_nav.pose.y_m-1.05f)<0.08f);
    assert(test_pwm_l==0 && test_pwm_r==0);
    reset_run();
}

/* Stage 25: Permanent wall memory in static maze (state=7 never erodes),
   speed-adaptive yaw rate scaling, and immediate reverse-start on rear paths. */
static void test_wall_memory_and_smooth_yaw(void) {
    reset_run();
    send("START,0,1,N\n");
    test_ms+=10; W4Control_Step(test_ms); W4Path_Poll();
    assert(W4Maze_HasBounds());
    /* 5 scans (4 published hits) at 0.35 m ahead (y = 1.40 m => row 106+28=134, col 106+7=113)
       lock the static maze wall into state=7. */
    for(unsigned i=0;i<5;++i) {
        test_ms+=100; W4Control_Step(test_ms);
        for(int deg=0;deg<360;deg+=3) {
            float rad=deg*W4_PI/180.0f;
            float d=(cosf(rad)>0.2f && fabsf(tanf(rad))<0.7f)?(350.0f/cosf(rad)):1200.0f;
            W4Maze_Point((float)deg,d,12,deg==0,test_ms);
        }
        W4Path_Poll();
    }
    assert(mapped_cell(MAX_GRID_SIZE/2+28,MAX_GRID_SIZE/2+7)=='#');
    /* Even after 8 pass-through scans directly across that locked wall, it must stay '#'. */
    for(unsigned i=0;i<8;++i) {
        test_ms+=100; W4Control_Step(test_ms);
        for(int deg=0;deg<360;deg+=3)
            W4Maze_Point((float)deg,1500.0f,12,deg==0,test_ms);
        W4Path_Poll();
    }
    assert(mapped_cell(MAX_GRID_SIZE/2+28,MAX_GRID_SIZE/2+7)=='#');

    /* Speed-adaptive yaw rate: 0.40 m/s cruise allows faster turning (>2.0 rad/s) than 0.18 m/s. */
    Point2D turn_path[21];
    for(unsigned i=0;i<=20;++i) turn_path[i]=(Point2D){0.05f*(float)i,0.0f};
    W4Pose p_turn={test_ms,0.0f,0.0f,W4_PI/2.0f,1}; /* facing +Y, path goes +X (-90 deg) */
    W4Noetic_Load(turn_path,21,&p_turn);
    W4NoeticCommand c_slow={0}, c_fast={0};
    for(unsigned i=0;i<60;++i) c_slow=W4Noetic_Step(&p_turn,0.18f,0.01f);
    W4Noetic_Load(turn_path,21,&p_turn);
    for(unsigned i=0;i<60;++i) c_fast=W4Noetic_Step(&p_turn,0.40f,0.01f);
    assert(c_slow.valid && c_fast.valid);
    assert(fabsf(c_fast.w) > fabsf(c_slow.w) + 0.4f);
    assert(fabsf(c_fast.w) > 2.2f);

    /* Path directly behind robot (-Y while facing +Y) starts in reverse immediately. */
    Point2D rear_path[15];
    for(unsigned i=0;i<15;++i) rear_path[i]=(Point2D){0.0f,-0.05f*(float)i};
    W4Pose p_rear={test_ms,0.0f,0.0f,W4_PI/2.0f,1};
    W4Noetic_Load(rear_path,15,&p_rear);
    W4NoeticCommand c_rev=W4Noetic_Step(&p_rear,0.25f,0.01f);
    assert(c_rev.valid && c_rev.v < 0.0f);
    reset_run();
}

#ifndef TEST_STAGE
#define TEST_STAGE 0
#endif
int main(void) {
    test_ms=100;
    W4Calibration_Apply(); W4Nav_Init(); assert(W4HardwareReady());
    /* Even before the first LiDAR scan arrives, MAZE starts planning cleanly without FAULT 9. */
    send("MAZE,0,0.8\n"); W4Path_Poll(); W4Path_Poll();
    assert(strstr(test_ack,"MAZE_ACCEPTED") && w4_nav.fault==0);
    reset_run();
#ifdef TEST_RETRY_ONLY
    if(TEST_STAGE==0 || TEST_STAGE==11) { maze_test_stage=11; test_retry_contract(); }
    return 0;
#endif
#ifdef TEST_DYNAMIC_ONLY
    if(TEST_STAGE==0 || TEST_STAGE==7) { maze_test_stage=7; drive_course(1,true); }
    return 0;
#endif
    if(TEST_STAGE==0 || TEST_STAGE==1) { maze_test_stage=1; test_route_contract(); }
    if(TEST_STAGE==0 || TEST_STAGE==2) { maze_test_stage=2; reset_run(); drive_room(false); }
    if(TEST_STAGE==0 || TEST_STAGE==3) { maze_test_stage=3; reset_run(); drive_room(true); }
    if(TEST_STAGE==0 || TEST_STAGE==4) { maze_test_stage=4; test_goal_xy_only(); }
    if(TEST_STAGE==0 || TEST_STAGE==5) { maze_test_stage=5; drive_course(1,false); }
    if(TEST_STAGE==0 || TEST_STAGE==6) { maze_test_stage=6; drive_course(2,false); }
    if(TEST_STAGE==0 || TEST_STAGE==7) { maze_test_stage=7; drive_course(1,true); }
    if(TEST_STAGE==0 || TEST_STAGE==8) { maze_test_stage=8; test_planner_edges(); }
    if(TEST_STAGE==0 || TEST_STAGE==9) { maze_test_stage=9; test_persistent_walls(); }
    if(TEST_STAGE==0 || TEST_STAGE==10) { maze_test_stage=10; test_five_metre_targets(); }
    if(TEST_STAGE==0 || TEST_STAGE==11) { maze_test_stage=11; test_retry_contract(); }
    if(TEST_STAGE==0 || TEST_STAGE==12) { maze_test_stage=12; test_return_to_start(); }
    if(TEST_STAGE==0 || TEST_STAGE==13) { maze_test_stage=13; test_narrow_and_near_wall(); }
    if(TEST_STAGE==0 || TEST_STAGE==14) { maze_test_stage=14; test_goal_ghost_recovery(); }
    if(TEST_STAGE==0 || TEST_STAGE==15) { maze_test_stage=15; test_adjacent_far_ghost(); }
    if(TEST_STAGE==0 || TEST_STAGE==16) { maze_test_stage=16; test_bump_stall_backoff_replan(); }
    if(TEST_STAGE==0 || TEST_STAGE==17) { maze_test_stage=17; test_rear_wall_blocks_backoff(); }
    if(TEST_STAGE==0 || TEST_STAGE==18) { maze_test_stage=18; test_stuck_limit_and_stop(); }
    if(TEST_STAGE==0 || TEST_STAGE==19) { maze_test_stage=19; test_goal_clamping_closed_loop(); }
    if(TEST_STAGE==0 || TEST_STAGE==20) { maze_test_stage=20; test_icp_3dof_yaw_correction(); }
    if(TEST_STAGE==0 || TEST_STAGE==21) { maze_test_stage=21; test_speed_adaptive_tracking(); }
    if(TEST_STAGE==0 || TEST_STAGE==22) { maze_test_stage=22; test_start_headings_and_hidden_bounds(); }
    if(TEST_STAGE==0 || TEST_STAGE==23) { maze_test_stage=23; test_return_to_non_zero_start(); }
    if(TEST_STAGE==0 || TEST_STAGE==24) { maze_test_stage=24; test_auto_roundtrip_start_exit_start(); }
    if(TEST_STAGE==0 || TEST_STAGE==25) { maze_test_stage=25; test_wall_memory_and_smooth_yaw(); }
    reset_run(); assert(!W4Maze_Fresh(test_ms));
    return 0;
}
