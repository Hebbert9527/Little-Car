#include "w4_nav.h"
#ifdef W4_MAZE
#include "w4_maze.h"
#include <stdio.h>
#endif
#include "w4_rtos.h"
#include "w4_runtime.h"
#include <math.h>
#include <string.h>
static W4Waypoint wp;
static bool have_wp,have_time;
static W4Pose reset_pose;
static float reset_offset;
static bool reset_maze_bounds;
static uint32_t last_ms,missing_since,arrival_since,command_since;
static bool arriving,missing,settling_goal,waypoint_corner,incoming_leg,stopping_at_corner;
typedef enum { ALIGNED, ALIGN_TURN, ALIGN_SETTLE } HeadingAlignment;
static HeadingAlignment alignment;
static bool after_corner;
static uint32_t alignment_since,alignment_stop_since,corner_stop_since;
static const float alignment_tolerance_rad=3.0f*W4_PI/180.0f;
static float straight_heading=W4_PI/2;
static float straight_start_x,straight_start_y,straight_trim;
static uint32_t controller_id;
static float segment_x,segment_y,final_heading,forward_speed;
static W4Pid heading_pid;
#ifdef W4_MAZE
static bool maze_loaded;
static uint32_t maze_route_seq;
typedef enum {
    MAZE_REC_NONE = 0,
    MAZE_REC_BRAKE,
    MAZE_REC_BACKOFF,
    MAZE_REC_PIVOT,
    MAZE_REC_SETTLE
} MazeRecoverState;
static MazeRecoverState maze_rec_state;
static uint32_t maze_rec_since,maze_rec_cooldown_until,maze_track_start_ms;
static uint32_t maze_prox_since,maze_rec_window_ms,maze_stuck_report_ms;
static float maze_rec_start_x,maze_rec_start_y,maze_rec_back_dist;
static float maze_rec_bump_x,maze_rec_bump_y,maze_rec_bump_theta;
static float maze_rec_last_x,maze_rec_last_y;
static float maze_rec_pivot_dir;
static float maze_stall_time[2];
static uint8_t maze_rec_attempts,maze_rec_reason;
static int8_t maze_rec_side;
static bool maze_stuck_latched;
#endif
static float stall_time[2],distance_travelled;
W4StraightCalibration w4_straight_cal={false,{0.3099f,0.3559f}};
volatile float w4_cruise_request;
static float cruise_limit;
static float cruise(float fallback,float dt) {
    float requested=w4_cruise_request;
    if(requested==0.0f) return cruise_limit=fallback;
    if(cruise_limit==0.0f) cruise_limit=requested;
    cruise_limit+=fmaxf(-0.45f*dt,fminf(0.45f*dt,requested-cruise_limit));
    return cruise_limit;
}
static unsigned quiet_samples;
static uint32_t quiet_stamp;
bool W4Control_CalibrationReady(uint32_t now) {
    return quiet_samples>=20 && now-quiet_stamp<=30 && !w4_stop_pending &&
        !w4_reset_pending && w4_nav.state!=W4_TRACKING && w4_nav.state!=W4_PLANNING;
}
bool W4Nav_ResetPoseEx(float x,float y,float theta,bool maze_bounds) {
    if(!isfinite(x)||!isfinite(y)||!isfinite(theta)||fabsf(x)>5.0f||fabsf(y)>5.0f) return false;
    W4ImuSample imu;
    if(!W4Imu_GetSnapshot(&imu)||!imu.valid||!imu.calibrated||
       W4Port_Millis()-imu.stamp_ms>200U||!isfinite(imu.heading_rad)) return false;
    float offset=W4Wrap(theta-imu.heading_rad*w4_config.imu_sign);
    uint32_t k=W4Port_Lock();
    bool ok=!w4_stop_pending&&!w4_reset_pending&&w4_nav.state!=W4_PLANNING&&w4_nav.state!=W4_TRACKING;
    if(ok) {
        reset_pose=(W4Pose){0,x,y,W4Wrap(theta),1};
        reset_offset=offset;
        reset_maze_bounds=maze_bounds;
        w4_reset_pending=true;
    }
    W4Port_Unlock(k); return ok;
}
bool W4Nav_ResetPose(float x,float y,float theta) {
    return W4Nav_ResetPoseEx(x,y,theta,false);
}
static void state(W4State s,uint32_t fault) {
    uint32_t k=W4Port_Lock(); w4_nav.state=s; w4_nav.fault=fault; W4Port_Unlock(k);
}
static void stop_control(void) {
#ifdef W4_MAZE
    maze_loaded=false;
    maze_route_seq=0;
    maze_rec_state=MAZE_REC_NONE;
    maze_rec_attempts=0;
    maze_rec_reason=0;
    maze_rec_side=0;
    maze_rec_since=0;
    maze_rec_cooldown_until=0;
    maze_track_start_ms=0;
    maze_prox_since=0;
    maze_rec_window_ms=0;
    maze_stuck_report_ms=0;
    maze_stuck_latched=false;
    maze_stall_time[0]=maze_stall_time[1]=0.0f;
    W4Noetic_Reset();
#endif
    have_wp=false; arriving=missing=settling_goal=stopping_at_corner=false;
    alignment=ALIGNED; forward_speed=0.0f;
    after_corner=false;
    cruise_limit=0.0f;
    straight_trim=0.0f;
    W4Pid_Reset(&heading_pid); stall_time[0]=stall_time[1]=0; W4Motor_Stop();
}
static void fault(uint32_t code) {
    stop_control();
    uint32_t k=W4Port_Lock();
    w4_nav.pose.valid=0;
    w4_nav.fault=code;
    w4_nav.state=W4_FAULT;
    W4Port_Unlock(k);
}
static void drive_wheels(float l,float r,float vl,float vr,float dt,uint32_t now,
                         uint32_t begin,bool fixed_distance,bool allow_stall_fault) {
    float req[2]={l,r},meas[2]={vl,vr};
    if(allow_stall_fault) {
        for(unsigned j=0;j<2;++j) {
            stall_time[j]=(fabsf(req[j])>0.03f&&fabsf(meas[j])<0.003f)?stall_time[j]+dt:0;
            if(stall_time[j]>1.0f) { fault(5); return; }
        }
    } else {
        stall_time[0]=stall_time[1]=0.0f;
    }
    w4_stats.tracking_us=W4Port_Micros()-begin-w4_stats.pose_us;
    uint32_t motor_begin=W4Port_Micros();
    /* STOP may arrive during the computation. Commit PWM atomically with the
       final latch check, so a completed STOP cannot be followed by new PWM. */
    W4Motor_SetWheelSpeeds(l,r);
    W4Motor_Update(vl,vr,dt,now,fixed_distance);
    w4_stats.motor_us=W4Port_Micros()-motor_begin;
}
static void begin_alignment(uint32_t now) {
    alignment=ALIGN_TURN;
    alignment_since=now;
    forward_speed=0.0f;
    W4Pid_Reset(&heading_pid);
    W4Motor_Stop();
}
static bool wheels_still(float left,float right) {
    return fabsf(left)<=0.02f&&fabsf(right)<=0.02f;
}
static bool align_heading(float error,float vl,float vr,float dt,uint32_t now,uint32_t begin) {
    if(now-alignment_since>=6000U) { fault(8); return false; }
    if(alignment==ALIGN_TURN) {
        if(fabsf(error)>alignment_tolerance_rad) {
            float limit=w4_config.max_w*w4_config.track_m*0.5f;
            /* Faster coarse corner pivot; taper with the remaining angle.
               Initial alignment still uses the lower angular limit. */
            if(after_corner) limit=fminf(w4_config.max_wheel,1.55f*limit);
            float speed=copysignf(fminf(limit,fmaxf(0.035f,0.22f*fabsf(error))),error);
            drive_wheels(-speed,speed,vl,vr,dt,now,begin,false,true);
            return false;
        }
        W4Motor_Stop();
        stall_time[0]=stall_time[1]=0.0f;
        alignment_stop_since=now;
        alignment=ALIGN_SETTLE;
        return false;
    }
    if(!wheels_still(vl,vr)) alignment_stop_since=now;
    if(now-alignment_stop_since<100U) return false;
    if(fabsf(error)>alignment_tolerance_rad) {
        alignment=ALIGN_TURN;
        return false;
    }
    alignment=ALIGNED;
    return true;
}
static float straight_correction(const W4Pose *pose,float heading,float lateral,float speed,float dt) {
    /* Aim gently back toward the starting line, with a 5 mm deadband. */
    float lateral_error=copysignf(fmaxf(0.0f,fabsf(lateral)-0.005f),lateral);
    float return_angle=atan2f(lateral_error,0.60f);
    float desired=heading-fmaxf(-0.175f,fminf(0.175f,return_angle));
    float error=W4Wrap(desired-pose->theta_rad);
    error=copysignf(fmaxf(0.0f,fabsf(error)-0.014f),error);

    /* Preserve the requested mean speed and keep both wheels forward. */
    float limit=fmaxf(0.0f,fminf(0.025f,fminf(speed*0.1f,w4_config.max_wheel-speed)));
    float wanted=fmaxf(-limit,fminf(limit,0.20f*error));
    float step=0.06f*dt;
    straight_trim+=fmaxf(-step,fminf(step,wanted-straight_trim));
    return straight_trim;
}
#ifdef W4_MAZE
static void begin_maze_recover(const W4NavSnapshot *n,uint32_t now,int8_t side,uint8_t reason) {
    if(maze_rec_attempts==0U || now-maze_rec_window_ms>15000U ||
       hypotf(n->pose.x_m-maze_rec_last_x,n->pose.y_m-maze_rec_last_y)>0.25f) {
        maze_rec_attempts=1U;
        maze_rec_window_ms=now;
    } else {
        ++maze_rec_attempts;
    }
    maze_rec_last_x=n->pose.x_m;
    maze_rec_last_y=n->pose.y_m;
    maze_stall_time[0]=maze_stall_time[1]=0.0f;
    maze_prox_since=0;
    W4Motor_Stop();
    if(maze_rec_attempts>3U) {
        maze_stuck_latched=true;
        maze_rec_state=MAZE_REC_NONE;
        maze_loaded=false;
        maze_stuck_report_ms=now;
        state(W4_PLANNING,0);
        W4Ack(n->cmd_id,"WAIT","STUCK_LIMIT");
        return;
    }
    maze_rec_state=MAZE_REC_BRAKE;
    maze_rec_since=now;
    maze_rec_side=side;
    maze_rec_reason=reason;
    maze_rec_bump_x=n->pose.x_m;
    maze_rec_bump_y=n->pose.y_m;
    maze_rec_bump_theta=n->pose.theta_rad;
    maze_rec_start_x=n->pose.x_m;
    maze_rec_start_y=n->pose.y_m;
    maze_rec_back_dist=0.0f;
}
static void step_maze_recover(const W4NavSnapshot *n,float vl,float vr,float dt,
                              uint32_t now,uint32_t begin) {
    W4MazeProximity prox;
    bool prox_ok=W4Maze_GetProximity(&prox,now);
    if(maze_rec_state==MAZE_REC_BRAKE) {
        W4Motor_Stop();
        if(now-maze_rec_since<100U) return;
        if(!wheels_still(vl,vr) && now-maze_rec_since<220U) return;
        maze_rec_start_x=n->pose.x_m;
        maze_rec_start_y=n->pose.y_m;
        maze_rec_back_dist=0.0f;
        maze_stall_time[0]=maze_stall_time[1]=0.0f;
        maze_rec_since=now;
        if(prox_ok && prox.rear_m<0.16f) {
            /* Rear wall is too close for straight backoff: gently pivot nose away. */
            if(maze_rec_side<0) maze_rec_pivot_dir=-1.0f;
            else if(maze_rec_side>0) maze_rec_pivot_dir=1.0f;
            else maze_rec_pivot_dir=(prox.fr_m>prox.fl_m)?-1.0f:1.0f;
            maze_rec_state=MAZE_REC_PIVOT;
        } else {
            maze_rec_state=MAZE_REC_BACKOFF;
        }
        return;
    }
    if(maze_rec_state==MAZE_REC_BACKOFF) {
        if(prox_ok && prox.rear_m<0.16f) {
            W4Motor_Stop();
            maze_rec_state=MAZE_REC_SETTLE;
            maze_rec_since=now;
            return;
        }
        float v_meas=0.5f*(vl+vr);
        if(v_meas<0.0f) maze_rec_back_dist+=(-v_meas)*dt;
        float disp=hypotf(n->pose.x_m-maze_rec_start_x,n->pose.y_m-maze_rec_start_y);
        if(now-maze_rec_since>=300U) {
            if(fabsf(vl)<0.008f && fabsf(vr)<0.008f) maze_stall_time[0]+=dt;
            else maze_stall_time[0]=0.0f;
        }
        if(maze_rec_back_dist>=0.10f || disp>=0.10f ||
           now-maze_rec_since>=1800U || maze_stall_time[0]>=0.30f) {
            W4Motor_Stop();
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_rec_state=MAZE_REC_SETTLE;
            maze_rec_since=now;
            return;
        }
        /* Backing away from a wall on the left (side=-1) requires v<0 and w>0
           so the robot center arcs toward -y_body (right), away from the wall. */
        float v_cmd=-0.09f;
        float w_cmd=(maze_rec_side<0)?0.35f:(maze_rec_side>0)?-0.35f:0.0f;
        float turn=w_cmd*w4_config.track_m*0.5f;
        float left=v_cmd-turn, right=v_cmd+turn;
        float peak=fmaxf(fabsf(left),fabsf(right));
        if(peak>w4_config.max_wheel) {
            left*=w4_config.max_wheel/peak; right*=w4_config.max_wheel/peak;
        }
        drive_wheels(left,right,vl,vr,dt,now,begin,false,false);
        return;
    }
    if(maze_rec_state==MAZE_REC_PIVOT) {
        if(now-maze_rec_since>=250U) {
            if(fabsf(vl)<0.008f && fabsf(vr)<0.008f) maze_stall_time[0]+=dt;
            else maze_stall_time[0]=0.0f;
        }
        if(now-maze_rec_since>=450U || maze_stall_time[0]>=0.25f) {
            W4Motor_Stop();
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_rec_state=MAZE_REC_SETTLE;
            maze_rec_since=now;
            return;
        }
        float turn=maze_rec_pivot_dir*0.55f*w4_config.track_m*0.5f;
        drive_wheels(-turn,turn,vl,vr,dt,now,begin,false,false);
        return;
    }
    /* MAZE_REC_SETTLE: let caster and wheels come to rest, then stamp & replan. */
    W4Motor_Stop();
    if(now-maze_rec_since<150U) return;
    if(!wheels_still(vl,vr) && now-maze_rec_since<300U) return;
    char line[96];
    int len=snprintf(line,sizeof line,"D,%lu,MAZE_RECOVER,%lu,%u,%d,%ld\n",
        (unsigned long)now,(unsigned long)n->cmd_id,(unsigned)maze_rec_reason,
        (int)maze_rec_side,lroundf(maze_rec_back_dist*1000.0f));
    if(len>0 && len<(int)sizeof line) (void)W4Telemetry_SubmitLine(line,(uint16_t)len);
    W4Pose bump_pose={now,maze_rec_bump_x,maze_rec_bump_y,maze_rec_bump_theta,1};
    W4Maze_NotifyBump(&bump_pose,maze_rec_side);
    maze_rec_state=MAZE_REC_NONE;
    maze_loaded=false;
    maze_rec_cooldown_until=now+1000U;
    maze_stall_time[0]=maze_stall_time[1]=0.0f;
    maze_prox_since=0;
    state(W4_PLANNING,0);
}
#endif
static void control_step(uint32_t now) {
    uint32_t begin=W4Port_Micros(),k=W4Port_Lock();
    bool stopping=w4_stop_pending;
    if(stopping) {
        w4_control_stop_epoch=w4_stop_epoch; w4_nav.state=W4_STOPPED;
        w4_nav.cmd_id=0; w4_reset_pending=false;
    }
    bool resetting=w4_reset_pending&&!stopping;
    if(resetting) {
#ifdef W4_MAZE
        W4Maze_Reset(reset_pose.x_m,reset_pose.y_m,reset_maze_bounds);
#endif
        w4_nav.pose=reset_pose; w4_nav.pose.stamp_ms=now;
        w4_config.imu_offset_rad=reset_offset;
        straight_heading=reset_pose.theta_rad;
        w4_nav.state=W4_STOPPED; w4_nav.fault=0; w4_nav.cmd_id=0;
        w4_nav.target_x=reset_pose.x_m; w4_nav.target_y=reset_pose.y_m;
        w4_nav.wp_index=0; w4_reset_pending=false; w4_pose_configured=true; have_time=false;
    }
    W4Port_Unlock(k);
    if(stopping) { stop_control(); last_ms=now; have_time=true; return; }
    W4EncoderDelta e; W4Encoder_TakeDelta(&e);
    /* Encoder acquisition may straddle the HAL millisecond tick. Use a time
       captured after the snapshot for freshness and this cycle's dt. */
    now=W4Port_Millis();
    /* Drain pre-reset edge counts, without integrating them in the new frame. */
    if(resetting) { stop_control(); last_ms=now; have_time=true; return; }
    float dt=have_time?(now-last_ms)*0.001f:0.01f; last_ms=now; have_time=true;
    float vl=0,vr=0;
    bool sensors=W4Pose_Update(now,&e,dt,&vl,&vr);
    w4_stats.pose_us=W4Port_Micros()-begin;
    W4NavSnapshot n; W4Nav_GetSnapshot(&n);
    bool active=n.state==W4_PLANNING||n.state==W4_TRACKING;
    k=W4Port_Lock();
    if(!active && sensors && e.left_delta==0 && e.right_delta==0) {
        if(now-quiet_stamp>30) quiet_samples=0;
        if(quiet_samples<20) ++quiet_samples;
        quiet_stamp=now;
    } else quiet_samples=0;
    W4Port_Unlock(k);
    if(!active) { stop_control(); return; }
    if(controller_id!=n.cmd_id) {
        stop_control(); controller_id=n.cmd_id; command_since=now;
        segment_x=n.pose.x_m; segment_y=n.pose.y_m; final_heading=n.pose.theta_rad;
    }
#ifdef W4_MAZE
    bool maze=W4Maze_Active(n.cmd_id);
    if(maze) {
        /* Match NoeticMaze: remove unnecessary FAULT 1/2/5/9/11 terminations.
           Keep driving continuously while mapping & hot-swapping routes in background. */
        if(!sensors) { W4Motor_Stop(); return; }
        if(maze_stuck_latched) {
            W4Motor_Stop();
            if(now-maze_stuck_report_ms>=1000U) {
                maze_stuck_report_ms=now;
                W4Ack(n.cmd_id,"WAIT","STUCK_LIMIT");
            }
            return;
        }
        if(maze_rec_state!=MAZE_REC_NONE) {
            step_maze_recover(&n,vl,vr,dt,now,begin);
            return;
        }
        if(!settling_goal && W4Maze_HasNewRoute(n.cmd_id,maze_route_seq)) {
            bool was_loaded=maze_loaded;
            if(W4Maze_LoadRoute(n.cmd_id,&n.pose,maze_loaded,&maze_route_seq)) {
                maze_loaded=true; missing=false; settling_goal=false;
                if(!was_loaded) {
                    maze_track_start_ms=now;
                    maze_stall_time[0]=maze_stall_time[1]=0.0f;
                    maze_prox_since=0;
                }
                state(W4_TRACKING,0);
            }
        }
        if(W4Maze_ImmediateBlocked()) {
            W4Motor_Stop();
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_prox_since=0;
            W4Maze_RequestReplan();
            return;
        }
        if(!maze_loaded) {
            W4Motor_Stop();
            return;
        }
        float speed_limit=fminf(w4_config.max_v,0.18f);
        speed_limit=fminf(cruise(speed_limit,dt),w4_config.max_v);
        W4NoeticCommand command=W4Maze_Track(&n.pose,speed_limit,dt);
        if(!command.valid) {
            /* Robot drifted off path: request background replan instead of FAULT 11. */
            W4Motor_Stop();
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_prox_since=0;
            W4Maze_RequestReplan();
            return;
        }
        k=W4Port_Lock(); w4_nav.wp_index=(uint16_t)command.index; W4Port_Unlock(k);
        if(command.reached || settling_goal) {
            W4Motor_Stop();
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_prox_since=0;
            if(!settling_goal || !wheels_still(vl,vr)) arrival_since=now;
            settling_goal=true;
            bool auto_ret=W4Maze_AutoReturnPending();
            uint32_t settle_ms=auto_ret?400U:200U;
            if(now-arrival_since>=settle_ms) {
                if(command.reached) {
                    if(auto_ret) {
                        float hx=0.0f, hy=0.0f;
                        W4Maze_GetHome(&hx,&hy);
                        char eline[96];
                        int elen=snprintf(eline,sizeof eline,"D,%lu,EXIT_REACHED,%lu,%ld,%ld\n",
                            (unsigned long)now,(unsigned long)n.cmd_id,
                            lroundf(n.pose.x_m*1000.0f),lroundf(n.pose.y_m*1000.0f));
                        if(elen>0 && elen<(int)sizeof eline)
                            (void)W4Telemetry_SubmitLine(eline,(uint16_t)elen);
                        W4Maze_TriggerAutoReturn(n.cmd_id);
                        k=W4Port_Lock();
                        if(w4_nav.cmd_id==n.cmd_id && !w4_stop_pending) {
                            w4_nav.target_x=hx; w4_nav.target_y=hy;
                            w4_nav.state=W4_PLANNING; w4_nav.wp_index=0;
                        }
                        W4Port_Unlock(k);
                        stop_control();
                        W4Ack(n.cmd_id,"OK","AUTO_RETURN_STARTED");
                    } else {
                        stop_control(); state(W4_ARRIVED,0);
                    }
                } else settling_goal=false;
            }
            return;
        }
        float turn=command.w*w4_config.track_m*0.5f;
        float left=command.v-turn,right=command.v+turn;
        float peak=fmaxf(fabsf(left),fabsf(right));
        if(peak>w4_config.max_wheel) {
            left*=w4_config.max_wheel/peak; right*=w4_config.max_wheel/peak;
        }
        /* Bump / tire-snag guard after startup grace period and recovery cooldown. */
        if(now-maze_track_start_ms>=300U && (int32_t)(now-maze_rec_cooldown_until)>=0) {
            W4MazeProximity prox;
            bool prox_ok=W4Maze_GetProximity(&prox,now);
            /* Channel 1: dual-encoder wheel stall detection (0.35 s). */
            float req[2]={left,right}, meas[2]={vl,vr};
            for(unsigned j=0;j<2;++j) {
                if(fabsf(req[j])>=0.04f && fabsf(meas[j])<0.008f) maze_stall_time[j]+=dt;
                else maze_stall_time[j]=0.0f;
            }
            if(maze_stall_time[0]>=0.35f || maze_stall_time[1]>=0.35f) {
                int8_t side=0;
                if(maze_stall_time[0]>=0.35f && maze_stall_time[1]<0.20f) side=-1;
                else if(maze_stall_time[1]>=0.35f && maze_stall_time[0]<0.20f) side=1;
                else if(prox_ok) {
                    if(prox.fl_m+0.03f<prox.fr_m) side=-1;
                    else if(prox.fr_m+0.03f<prox.fl_m) side=1;
                }
                begin_maze_recover(&n,now,side,1U);
                return;
            }
            /* Channel 2: zero-lag speed-adaptive raw LiDAR proximity guard around front/tire flanks. */
            if(prox_ok && command.v>0.03f) {
                float v_meas=fmaxf(0.0f,0.5f*(vl+vr));
                float front_guard=fmaxf(0.14f,0.105f+0.22f*v_meas);
                float flank_guard=fmaxf(0.13f,0.105f+0.15f*v_meas);
                uint32_t prox_debounce_ms=(v_meas>0.22f)?50U:100U;
                int8_t prox_side=0;
                uint8_t prox_reason=0;
                if(prox.front_m<front_guard) {
                    prox_reason=2U;
                    if(prox.fl_m+0.03f<prox.fr_m) prox_side=-1;
                    else if(prox.fr_m+0.03f<prox.fl_m) prox_side=1;
                } else if(prox.fl_m<flank_guard && command.w>=-0.05f) {
                    prox_reason=3U; prox_side=-1;
                } else if(prox.fr_m<flank_guard && command.w<=0.05f) {
                    prox_reason=3U; prox_side=1;
                }
                if(prox_reason) {
                    if(!maze_prox_since) maze_prox_since=now;
                    if(now-maze_prox_since>=prox_debounce_ms) {
                        begin_maze_recover(&n,now,prox_side,prox_reason);
                        return;
                    }
                } else {
                    maze_prox_since=0;
                }
            } else {
                maze_prox_since=0;
            }
        } else {
            maze_stall_time[0]=maze_stall_time[1]=0.0f;
            maze_prox_since=0;
        }
        drive_wheels(left,right,vl,vr,dt,now,begin,command.v>0,false);
        return;
    }
#endif
    if(now-command_since>120000) { fault(2); return; }
    if(!sensors && n.state==W4_TRACKING) { fault(1); return; }
    bool starting_distance=false;
    if(!have_wp) {
        W4Waypoint next;
        /* bounded stale drain: avoid monopolising a high-priority task */
        for(unsigned j=0;j<64&&osMessageQueueGet(Q_Path,&next,0,0)==osOK;++j) {
            if(next.cmd_id!=n.cmd_id) { ++w4_stats.stale_wp; continue; }
            /* A waypoint for this command proves the planner accepted it.
               Until then it may still reject missing calibration or pose. */
            if(!sensors) { fault(1); return; }
            if(!isfinite(next.x_m)||!isfinite(next.y_m)) { fault(3); return; }
            wp=next; have_wp=true; missing=false;
            if(wp.index==W4_DISTANCE_WAYPOINT) {
                if(wp.y_m<0.0f||wp.y_m>5.0f) { fault(3); return; }
                distance_travelled=0.0f;
                starting_distance=true;
                if(wp.y_m>0.0f&&fabsf(W4Wrap(straight_heading-n.pose.theta_rad))>alignment_tolerance_rad)
                    begin_alignment(now);
                k=W4Port_Lock();
                w4_nav.wp_index=0; w4_nav.state=W4_TRACKING;
                W4Port_Unlock(k);
                break;
            }
            uint16_t type=wp.index;
            waypoint_corner=(type&W4_CORNER_WAYPOINT)!=0;
            incoming_leg=(type&W4_WAYPOINT_INCOMING_LEG)!=0;
            wp.index&=W4_WAYPOINT_INDEX_MASK;
            if(hypotf(wp.x_m-segment_x,wp.y_m-segment_y)>0.0001f||
               (type&(W4_WAYPOINT_AXIS_X|W4_WAYPOINT_AXIS_Y))) {
                bool negative=(type&W4_WAYPOINT_NEGATIVE)!=0;
                float next_heading=atan2f(wp.y_m-segment_y,wp.x_m-segment_x);
                if(type&W4_WAYPOINT_AXIS_Y) next_heading=negative?-W4_PI/2:W4_PI/2;
                if(type&W4_WAYPOINT_AXIS_X) next_heading=negative?W4_PI:0.0f;
                if((wp.index==0&&fabsf(W4Wrap(next_heading-n.pose.theta_rad))>alignment_tolerance_rad)||
                   (wp.index>0&&fabsf(W4Wrap(next_heading-final_heading))>0.15f))
                    begin_alignment(now);
                final_heading=next_heading;
            }
            k=W4Port_Lock(); w4_nav.wp_index=wp.index; w4_nav.state=W4_TRACKING; W4Port_Unlock(k);
            break;
        }
        if(!have_wp) {
            W4Motor_Stop();
            forward_speed=0.0f;
            if(!missing) { missing=true; missing_since=now; }
            if(now-missing_since>1000) fault(4);
            return; /* empty queue is never arrival */
        }
    }
    if(alignment!=ALIGNED) {
        float heading=wp.index==W4_DISTANCE_WAYPOINT?straight_heading:final_heading;
        if(!align_heading(W4Wrap(heading-n.pose.theta_rad),vl,vr,dt,now,begin)) return;
        starting_distance=true;
    }
    if(wp.index==W4_DISTANCE_WAYPOINT) {
        if(starting_distance) {
            straight_start_x=n.pose.x_m;
            straight_start_y=n.pose.y_m;
            /* Project the displayed target after any initial pivot. */
            float target_x=n.pose.x_m+wp.y_m*cosf(straight_heading);
            float target_y=n.pose.y_m+wp.y_m*sinf(straight_heading);
            k=W4Port_Lock();
            w4_nav.target_x=target_x; w4_nav.target_y=target_y;
            W4Port_Unlock(k);
        } else {
            distance_travelled+=0.5f*(vl+vr)*dt;
        }
        if(distance_travelled>=wp.y_m) {
            stop_control(); state(W4_ARRIVED,0);
            return;
        }
        float speed=w4_config.max_v;
        if(w4_straight_cal.enabled) speed=0.18f;
        speed=cruise(speed,dt);
        float lateral=(n.pose.y_m-straight_start_y)*cosf(straight_heading)
                     -(n.pose.x_m-straight_start_x)*sinf(straight_heading);
        float trim=straight_correction(&n.pose,straight_heading,lateral,speed,dt);
        drive_wheels(speed-trim,speed+trim,vl,vr,dt,now,begin,true,true);
        return;
    }
    float dx=wp.x_m-n.pose.x_m,dy=wp.y_m-n.pose.y_m,d=hypotf(dx,dy);
    float tol=wp.last?w4_config.position_tol:0.008f;
    float desired=atan2f(dy,dx);
    float c=cosf(final_heading),s=sinf(final_heading);
    float goal_dx=n.target_x-wp.x_m,goal_dy=n.target_y-wp.y_m;
    bool final_leg=!incoming_leg;
    bool corner=waypoint_corner;
    float to_waypoint=c*dx+s*dy;
    float cross_track=s*dx-c*dy;
    if(corner) {
        /* Start the stop from the along-leg progress. Lateral error cannot
           veto the corner once the wheels have stopped. */
        if(to_waypoint<=0.015f||stopping_at_corner) {
            W4Motor_Stop();
            forward_speed=0.0f;
            if(!stopping_at_corner||!wheels_still(vl,vr)) corner_stop_since=now;
            stopping_at_corner=true;
            if(now-corner_stop_since<100U) return;
            stopping_at_corner=false;
            after_corner=true;
            segment_x=wp.x_m; segment_y=wp.y_m; have_wp=false;
            return;
        }
    }
    /* Increase lookahead during faster travel to avoid hunting across the line. */
    float lookahead=0.20f+0.90f*forward_speed;
    float speed_limit=w4_config.max_v;
    if(after_corner) {
        /* Leave room for unequal loaded wheels to steer after the pivot.
           Keep the line correction gradual even as the car starts or slows. */
        speed_limit=fminf(speed_limit,0.18f);
        lookahead=fmaxf(lookahead,0.36f);
    }
    bool recover_point=wp.last&&to_waypoint<0.02f&&d>=tol;
    speed_limit=cruise(speed_limit,dt);
    if(!recover_point) desired=W4Wrap(final_heading-atan2f(cross_track,lookahead));
    if(!wp.last&&!corner&&(d<tol||to_waypoint<=tol)) {
        /* Keep the speed loop through collinear samples. The next cycle
           stops for a missing point or a change of segment heading. */
        segment_x=wp.x_m; segment_y=wp.y_m; have_wp=false;
        return;
    }
    if(wp.last) {
        /* Near the position boundary, retain the final heading while the car
           pivots. Switching to the bearing of the goal reverses the pivot. */
        if(!settling_goal&&d<tol) {
            settling_goal=true;
            W4Pid_Reset(&heading_pid);
        } else if(settling_goal&&d>tol+0.015f) {
            settling_goal=arriving=false;
            forward_speed=0.0f;
            W4Motor_Stop();
            W4Pid_Reset(&heading_pid);
            return;
        }
        if(settling_goal) desired=final_heading;
    }
    float error=W4Wrap(desired-n.pose.theta_rad);
    if(settling_goal&&fabsf(error)<w4_config.heading_tol) {
        W4Motor_Stop();
        if(d>=tol) {
            settling_goal=arriving=false;
            forward_speed=0.0f;
            W4Pid_Reset(&heading_pid);
            return;
        }
        if(!arriving) { arriving=true; arrival_since=now; }
        if(now-arrival_since>=200) {
            stop_control();
            state(W4_ARRIVED,0);
        }
        return;
    }
    arriving=false;

    /* The planned legs are orthogonal. Projecting the goal onto the
       current leg gives the next corner or the final goal on that leg. */
    float remaining=wp.last?d:c*(dx+goal_dx)+s*(dy+goal_dy);
    float stop_margin=final_leg?w4_config.position_tol:0.015f;
    /* Coast measurements showed the corner approach needed more room to slow. */
    float braking_gain=final_leg?0.8f:0.30f;
    float braking_speed=sqrtf(braking_gain*fmaxf(0.0f,remaining-stop_margin));
    float approach=fminf(speed_limit,fmaxf(0.065f,braking_speed));
    float forward_factor=cosf(fminf(fabsf(error),0.55f));
    float v=(settling_goal||d<tol||(final_leg&&fabsf(error)>0.50f))?
        0.0f:approach*forward_factor;
    v=fminf(v,fmaxf(0.075f,forward_speed+0.45f*dt));
    forward_speed=v;
    /* Keep the planned second-leg axis as reference even if the caster
       displaces the chassis during the pivot. Preserve terminal recovery. */
    if(after_corner && v>0.0f && !recover_point) {
        float trim=straight_correction(&n.pose,final_heading,cross_track,v,dt);
        drive_wheels(v-trim,v+trim,vl,vr,dt,now,begin,true,true);
        return;
    }
    if(heading_pid.have_previous)
        heading_pid.previous=error-W4Wrap(error-heading_pid.previous);
    float heading_kp=v>0.0f?0.65f*w4_config.heading_kp:w4_config.heading_kp;
    float heading_kd=v>0.0f?0.10f:w4_config.heading_kd;
    float w=W4Pid_Update(&heading_pid,error,dt,heading_kp,w4_config.heading_ki,
                        heading_kd,w4_config.max_w);
    float turn_speed=w*w4_config.track_m*0.5f;
    /* A tracking correction can slow the inner wheel; a stopped turn can
       still command opposite directions when joining the next segment. */
    if(v>0.0f) turn_speed=fmaxf(-0.85f*v,fminf(0.85f*v,turn_speed));
    float l=v-turn_speed,r=v+turn_speed;
    float peak=fmaxf(fabsf(l),fabsf(r));
    if(peak>w4_config.max_wheel) { l*=w4_config.max_wheel/peak; r*=w4_config.max_wheel/peak; }
    drive_wheels(l,r,vl,vr,dt,now,begin,false,true);
}
void W4Control_Step(uint32_t now) {
    uint32_t begin=W4Port_Micros();
    w4_stats.pose_us=w4_stats.tracking_us=w4_stats.motor_us=0;
    control_step(now);
    w4_stats.cycle_us=W4Port_Micros()-begin;
    if(w4_stats.cycle_us>w4_stats.max_cycle_us) w4_stats.max_cycle_us=w4_stats.cycle_us;
}
void W4ControlTask(void *argument) {
    (void)argument;
    uint32_t period=osKernelGetTickFreq()/100,deadline=osKernelGetTickCount();
    if(period==0||osKernelGetTickFreq()!=1000) { W4Motor_Stop(); return; }
    for(;;) {
        W4Runtime_Begin(W4_TASK_CONTROL,deadline);
        W4Control_Step(W4Port_Millis());
        W4Runtime_End(W4_TASK_CONTROL,period);
        deadline+=period;
        uint32_t now=osKernelGetTickCount();
        if((int32_t)(deadline-now)<=0) {
            ++w4_stats.deadline_miss;
#ifndef W4_MAZE
            W4NavSnapshot n; W4Nav_GetSnapshot(&n);
            if(n.state==W4_PLANNING||n.state==W4_TRACKING) fault(6); else W4Motor_Stop();
#endif
            deadline=now+period; /* discard expired releases, no catch-up spin */
        }
        (void)osDelayUntil(deadline);
    }
}
