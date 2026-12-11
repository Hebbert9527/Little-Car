#ifdef W4_MAZE
/* Core functions copied from NoeticMaze startMotion.c (MIT).
   RTOS, robot-state, DSP and motor ports use the existing Week4 interfaces. */
#include "w4_noetic_motion.h"
#include <math.h>
#include <float.h>
#include <string.h>
#define PATH_PROJECTION_MAX_DIST_M 0.22f
#define PATH_PROGRESS_MAX_STEP_M 0.06f
#define PATH_SEARCH_BACK_WINDOW 12
#define PATH_SEARCH_FORWARD_WINDOW 20
#define PATH_MIN_SEG_LEN_M 0.002f
#define TRACK_LOOKAHEAD_DIST_M 0.18f
#define TRACK_LOOKAHEAD_CORNER_M 0.11f
#define TRACK_HEADING_KP (motion_heading_kp)
#define TRACK_MAX_YAW_RATE_DEG_S (motion_max_yaw_deg_s)
#define TRACK_TURN_SLOWDOWN_START_DEG 10.0f
#define TRACK_TURN_SLOWDOWN_STOP_DEG 40.0f
#define TRACK_GOAL_SLOWDOWN_DIST_M 0.25f
#define TRACK_GOAL_STOP_DIST_M (motion_goal_tol_m > 0.0f ? motion_goal_tol_m : w4_config.position_tol)
#define TRACK_MIN_LINEAR_M_S 0.08f
#define TRACK_MAX_LINEAR_M_S (motion_speed_limit)
#define TRACK_ENABLE_LINEAR_SLEW 1
#define TRACK_LINEAR_ACCEL_LIMIT_M_S2 0.70f
#define TRACK_LINEAR_DECEL_LIMIT_M_S2 1.00f
#define TRACK_YAW_ACCEL_LIMIT_DEG_S2 750.0f
#define TRACK_CORNER_PREVIEW_SPEED_M_S 0.20f
#define TRACK_NO_REVERSE_SWITCH_GOAL_DIST_M 0.15f
#define arm_cos_f32 cosf
#define arm_sin_f32 sinf
#define Robot_RadToDeg(x) ((x)*180.0f/W4_PI)
static void arm_sqrt_f32(float x,float *out) { *out=sqrtf(x); }
typedef struct { float global_fast_x_m,global_fast_y_m,global_fast_theta_rad; } RobotState_t;
typedef struct { const Point2D *path_ptr; int path_len; uint32_t sequence; } GlobalPathSnapshot;
static float motion_dt=0.01f,motion_speed_limit=0.18f,motion_lookahead=0.18f;
static float motion_max_yaw_deg_s=108.0f,motion_heading_kp=2.7f,motion_goal_tol_m=0.0f;
#define TRACK_DIRECTION_FORWARD 1
#define TRACK_DIRECTION_REVERSE (-1)
#define TRACK_DIRECTION_SWITCH_DIST_M 0.04f
#define TRACK_DIRECTION_HYSTERESIS_DEG 8.0f
#define TRACK_PROJECTION_STALE_LIMIT 5U

/* Week4 control checks the timestamped, calibrated IMU snapshot. */

static Point2D s_motion_path_buffer[MAX_PATH_LEN];
static float s_motion_path_arc_len[MAX_PATH_LEN];
static uint16_t s_motion_path_len = 0U;
static uint32_t s_motion_path_sequence = 0U;
static int s_last_projection_index = 0;
static float s_progress_s_m = 0.0f;
static float s_track_last_linear_cmd_m_s = 0.0f;
static float s_track_last_yaw_cmd_deg_s = 0.0f;
static int8_t s_track_direction = TRACK_DIRECTION_FORWARD;
static uint8_t s_projection_stale_count = TRACK_PROJECTION_STALE_LIMIT;

typedef struct {
    Point2D point;
    float progress_s_m;
    float dist_sq_m;
    int segment_index;
    bool valid;
} PathProjectionResult;

typedef struct {
    Point2D lookahead_point;
    Point2D goal_point;
    float goal_dist_m;
    float heading_error_deg;
    float linear_cmd_m_s;
    float yaw_rate_cmd_deg_s;
    bool valid;
    bool goal_reached;
} TrackingCommand;

static PathProjectionResult Motion_Find_Local_Projection(float robot_x, float robot_y);
static PathProjectionResult Motion_Find_Global_Projection(float robot_x, float robot_y);
static Point2D Motion_Select_Lookahead_Point(float current_progress_s);

static Point2D Motion_MapPoint_To_BodyFrame(const RobotState_t* current_robot_state, const Point2D* map_point)
{
    Point2D body_point = {0};
    float dx;
    float dy;
    float cos_theta;
    float sin_theta;

    if ((current_robot_state == NULL) || (map_point == NULL)) {
        return body_point;
    }

    dx = map_point->x - current_robot_state->global_fast_x_m;
    dy = map_point->y - current_robot_state->global_fast_y_m;
    cos_theta = arm_cos_f32(current_robot_state->global_fast_theta_rad);
    sin_theta = arm_sin_f32(current_robot_state->global_fast_theta_rad);

    body_point.x = (cos_theta * dx) + (sin_theta * dy);
    body_point.y = (-sin_theta * dx) + (cos_theta * dy);
    return body_point;
}

static float Motion_Clamp(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float Motion_Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float Motion_Distance_Between(const Point2D* a, const Point2D* b)
{
    float distance = 0.0f;

    if ((a == NULL) || (b == NULL)) {
        return 0.0f;
    }

    arm_sqrt_f32(((a->x - b->x) * (a->x - b->x)) + ((a->y - b->y) * (a->y - b->y)), &distance);
    return distance;
}

static float Motion_Apply_Linear_Slew(float desired_linear_m_s)
{
#if TRACK_ENABLE_LINEAR_SLEW
    bool braking = (Motion_Abs(desired_linear_m_s) < Motion_Abs(s_track_last_linear_cmd_m_s)) ||
                   (desired_linear_m_s * s_track_last_linear_cmd_m_s < 0.0f);
    float rate = braking ? TRACK_LINEAR_DECEL_LIMIT_M_S2 : TRACK_LINEAR_ACCEL_LIMIT_M_S2;
    float max_step = rate * motion_dt;
    float delta = desired_linear_m_s - s_track_last_linear_cmd_m_s;

    if (delta > max_step) {
        desired_linear_m_s = s_track_last_linear_cmd_m_s + max_step;
    } else if (delta < -max_step) {
        desired_linear_m_s = s_track_last_linear_cmd_m_s - max_step;
    }
#endif

    s_track_last_linear_cmd_m_s = desired_linear_m_s;
    return desired_linear_m_s;
}

static float Motion_Apply_Yaw_Slew(float desired_yaw_deg_s)
{
    float max_step = TRACK_YAW_ACCEL_LIMIT_DEG_S2 * motion_dt;
    float delta = desired_yaw_deg_s - s_track_last_yaw_cmd_deg_s;
    if (delta > max_step) {
        desired_yaw_deg_s = s_track_last_yaw_cmd_deg_s + max_step;
    } else if (delta < -max_step) {
        desired_yaw_deg_s = s_track_last_yaw_cmd_deg_s - max_step;
    }
    s_track_last_yaw_cmd_deg_s = desired_yaw_deg_s;
    return desired_yaw_deg_s;
}

static float Motion_Compute_Turn_Scale(float abs_heading_error_deg)
{
    if (abs_heading_error_deg <= TRACK_TURN_SLOWDOWN_START_DEG) {
        return 1.0f;
    }

    if (abs_heading_error_deg >= TRACK_TURN_SLOWDOWN_STOP_DEG) {
        return 0.0f;
    }

    return (TRACK_TURN_SLOWDOWN_STOP_DEG - abs_heading_error_deg) /
           (TRACK_TURN_SLOWDOWN_STOP_DEG - TRACK_TURN_SLOWDOWN_START_DEG);
}

static float Motion_Compute_Goal_Scale(float goal_dist_m)
{
    float stop_dist = TRACK_GOAL_STOP_DIST_M;
    float brake_dist = (motion_speed_limit * motion_speed_limit) /
                       (2.0f * TRACK_LINEAR_DECEL_LIMIT_M_S2) + 0.12f;
    float slow_dist = fmaxf(TRACK_GOAL_SLOWDOWN_DIST_M, brake_dist);
    if (goal_dist_m >= slow_dist) {
        return 1.0f;
    }

    if (goal_dist_m <= stop_dist) {
        return 0.0f;
    }

    return (goal_dist_m - stop_dist) / (slow_dist - stop_dist);
}

/* Preview upcoming path curvature over ~0.35..0.50 m so higher straight-line
   cruise speeds smoothly slow to ~0.18 m/s before entering a sharp maze bend. */
static float Motion_Preview_Corner_Cap(float current_progress_s)
{
    if (s_motion_path_len < 3U || motion_speed_limit <= TRACK_CORNER_PREVIEW_SPEED_M_S) {
        return motion_speed_limit;
    }
    float horizon = fmaxf(0.30f, motion_speed_limit * 0.95f);
    Point2D p_now = s_motion_path_buffer[s_last_projection_index];
    Point2D p_near = Motion_Select_Lookahead_Point(current_progress_s);
    float dx0 = p_near.x - p_now.x, dy0 = p_near.y - p_now.y;
    if (dx0 * dx0 + dy0 * dy0 < 1e-5f) {
        return motion_speed_limit;
    }
    float base_ang = atan2f(dy0, dx0);
    float max_turn_deg = 0.0f;
    float limit_s = current_progress_s + horizon;
    for (uint16_t i = (uint16_t)s_last_projection_index; i + 1U < s_motion_path_len; ++i) {
        if (s_motion_path_arc_len[i] > limit_s) break;
        float sx = s_motion_path_buffer[i + 1U].x - s_motion_path_buffer[i].x;
        float sy = s_motion_path_buffer[i + 1U].y - s_motion_path_buffer[i].y;
        if (sx * sx + sy * sy < 1e-5f) continue;
        float diff = Motion_Abs(Robot_RadToDeg(W4Wrap(atan2f(sy, sx) - base_ang)));
        if (diff > max_turn_deg) max_turn_deg = diff;
    }
    if (max_turn_deg <= 20.0f) return motion_speed_limit;
    float t = Motion_Clamp((max_turn_deg - 20.0f) / 30.0f, 0.0f, 1.0f);
    return motion_speed_limit - t * (motion_speed_limit - TRACK_CORNER_PREVIEW_SPEED_M_S);
}

static Point2D Motion_Select_Lookahead_Point(float current_progress_s)
{
    Point2D selected_point = {0};
    float target_progress_s = current_progress_s + motion_lookahead;

    if (s_motion_path_len == 0U) {
        return selected_point;
    }

    selected_point = s_motion_path_buffer[s_motion_path_len - 1U];
    for (uint16_t i = 0U; i < s_motion_path_len; ++i) {
        if (s_motion_path_arc_len[i] >= target_progress_s) {
            selected_point = s_motion_path_buffer[i];
            break;
        }
    }

    return selected_point;
}

static float Motion_Compute_Heading_Error_For_Direction(const Point2D* lookahead_body_point, int8_t direction)
{
    if (lookahead_body_point == NULL) {
        return 0.0f;
    }

    if (direction == TRACK_DIRECTION_REVERSE) {
        return Robot_RadToDeg(atan2f(-lookahead_body_point->y, -lookahead_body_point->x));
    }

    return Robot_RadToDeg(atan2f(lookahead_body_point->y, lookahead_body_point->x));
}

static void Motion_Update_Track_Direction(const Point2D* lookahead_body_point, float goal_dist_m)
{
    float forward_error;
    float reverse_error;

    if ((lookahead_body_point == NULL) || (s_projection_stale_count != 0U) ||
        (goal_dist_m <= TRACK_NO_REVERSE_SWITCH_GOAL_DIST_M)) {
        return;
    }

    forward_error = Motion_Abs(Motion_Compute_Heading_Error_For_Direction(lookahead_body_point,
                                                                           TRACK_DIRECTION_FORWARD));
    reverse_error = Motion_Abs(Motion_Compute_Heading_Error_For_Direction(lookahead_body_point,
                                                                           TRACK_DIRECTION_REVERSE));

    if (s_track_direction == TRACK_DIRECTION_FORWARD) {
        if ((lookahead_body_point->x < -TRACK_DIRECTION_SWITCH_DIST_M) &&
            ((reverse_error + TRACK_DIRECTION_HYSTERESIS_DEG) < forward_error)) {
            s_track_direction = TRACK_DIRECTION_REVERSE;
        }
    } else {
        if ((lookahead_body_point->x > TRACK_DIRECTION_SWITCH_DIST_M) &&
            ((forward_error + TRACK_DIRECTION_HYSTERESIS_DEG) < reverse_error)) {
            s_track_direction = TRACK_DIRECTION_FORWARD;
        }
    }
}

static void Motion_Mark_Projection_Stale(void)
{
    if (s_projection_stale_count < TRACK_PROJECTION_STALE_LIMIT) {
        s_projection_stale_count++;
    }
}

static TrackingCommand Motion_Build_Tracking_Command(const RobotState_t* current_robot_state)
{
    TrackingCommand cmd = {0};
    Point2D robot_point;
    Point2D lookahead_body_point;
    float abs_heading_error_deg;
    float desired_linear_m_s;
    float direction;

    if ((current_robot_state == NULL) ||
        (s_motion_path_len == 0U) ||
        (s_projection_stale_count >= TRACK_PROJECTION_STALE_LIMIT)) {
        return cmd;
    }

    robot_point.x = current_robot_state->global_fast_x_m;
    robot_point.y = current_robot_state->global_fast_y_m;
    cmd.goal_point = s_motion_path_buffer[s_motion_path_len - 1U];
    cmd.lookahead_point = Motion_Select_Lookahead_Point(s_progress_s_m);
    cmd.goal_dist_m = Motion_Distance_Between(&robot_point, &cmd.goal_point);

    lookahead_body_point = Motion_MapPoint_To_BodyFrame(current_robot_state, &cmd.lookahead_point);
    Motion_Update_Track_Direction(&lookahead_body_point, cmd.goal_dist_m);

    direction = (s_track_direction == TRACK_DIRECTION_REVERSE) ? -1.0f : 1.0f;
    cmd.heading_error_deg = Motion_Compute_Heading_Error_For_Direction(&lookahead_body_point,
                                                                       s_track_direction);

    abs_heading_error_deg = Motion_Abs(cmd.heading_error_deg);

    /* Dynamically shorten lookahead on sharp bends (15..35 deg) so differential
       drive does not cut across inner maze corners and snag tires. */
    float straight_lookahead = motion_lookahead;
    if (abs_heading_error_deg > 15.0f) {
        float t = Motion_Clamp((abs_heading_error_deg - 15.0f) / 20.0f, 0.0f, 1.0f);
        motion_lookahead = straight_lookahead - t * (straight_lookahead - TRACK_LOOKAHEAD_CORNER_M);
        cmd.lookahead_point = Motion_Select_Lookahead_Point(s_progress_s_m);
        lookahead_body_point = Motion_MapPoint_To_BodyFrame(current_robot_state, &cmd.lookahead_point);
        cmd.heading_error_deg = Motion_Compute_Heading_Error_For_Direction(&lookahead_body_point,
                                                                           s_track_direction);
        abs_heading_error_deg = Motion_Abs(cmd.heading_error_deg);
    }

    // 计算角速度（自动随直线速度适配上限与增益，并做平滑加速度斜坡）
    cmd.yaw_rate_cmd_deg_s = TRACK_HEADING_KP * cmd.heading_error_deg;
    cmd.yaw_rate_cmd_deg_s = Motion_Clamp(cmd.yaw_rate_cmd_deg_s,
                                          -TRACK_MAX_YAW_RATE_DEG_S,
                                          TRACK_MAX_YAW_RATE_DEG_S);

    cmd.goal_reached = (cmd.goal_dist_m <= TRACK_GOAL_STOP_DIST_M);

    if (cmd.goal_reached) {
        cmd.linear_cmd_m_s = 0.0f;
        cmd.yaw_rate_cmd_deg_s = 0.0f;
        s_track_last_linear_cmd_m_s = 0.0f;
        s_track_last_yaw_cmd_deg_s = 0.0f;
        cmd.valid = true;
        return cmd;
    }

    cmd.yaw_rate_cmd_deg_s = Motion_Apply_Yaw_Slew(cmd.yaw_rate_cmd_deg_s);

    // 计算线速度标量（直道快、前方急弯提前预减速、偏角与终点降速）
    desired_linear_m_s = Motion_Preview_Corner_Cap(s_progress_s_m);
    desired_linear_m_s *= Motion_Compute_Turn_Scale(abs_heading_error_deg);
    desired_linear_m_s *= Motion_Compute_Goal_Scale(cmd.goal_dist_m);

    if ((desired_linear_m_s > 0.0f) && (desired_linear_m_s < TRACK_MIN_LINEAR_M_S)) {
        desired_linear_m_s = fminf(motion_speed_limit, TRACK_MIN_LINEAR_M_S);
    }

    // 【修改点3】赋予速度方向，并将限幅下界改为允许最大的倒车速度
    desired_linear_m_s *= direction;
    cmd.linear_cmd_m_s = Motion_Clamp(desired_linear_m_s,
                                      -TRACK_MAX_LINEAR_M_S,
                                      TRACK_MAX_LINEAR_M_S);

    // 现有的线性加速度约束平滑函数（Motion_Apply_Linear_Slew）天然兼容正负值过渡，无需修改
    cmd.linear_cmd_m_s = Motion_Apply_Linear_Slew(cmd.linear_cmd_m_s);
    cmd.valid = true;
    return cmd;
}

static void Motion_Reset_Runtime_Path(void)
{
    s_motion_path_len = 0U;
    s_motion_path_sequence = 0U;
    s_last_projection_index = 0;
    s_progress_s_m = 0.0f;
    s_track_last_linear_cmd_m_s = 0.0f;
    s_track_last_yaw_cmd_deg_s = 0.0f;
    s_track_direction = TRACK_DIRECTION_FORWARD;
    motion_goal_tol_m = 0.0f;
    s_projection_stale_count = TRACK_PROJECTION_STALE_LIMIT;
    memset(s_motion_path_arc_len, 0, sizeof(s_motion_path_arc_len));

}

static bool Motion_Projection_Is_Usable(const PathProjectionResult* projection)
{
    float max_projection_dist_sq = PATH_PROJECTION_MAX_DIST_M * PATH_PROJECTION_MAX_DIST_M;

    return (projection != NULL) &&
           projection->valid &&
           (projection->dist_sq_m <= max_projection_dist_sq);
}

static void Motion_Load_New_Path(const GlobalPathSnapshot* path_snapshot,
                                 const RobotState_t* current_robot_state)
{
    if ((path_snapshot == NULL) || (path_snapshot->path_ptr == NULL) || (path_snapshot->path_len <= 0)) {
        Motion_Reset_Runtime_Path();
        return;
    }

    uint16_t safe_len = (uint16_t)path_snapshot->path_len;
    if (safe_len > MAX_PATH_LEN) {
        safe_len = MAX_PATH_LEN;
    }

    memcpy(s_motion_path_buffer, path_snapshot->path_ptr, ((size_t)safe_len) * sizeof(Point2D));

    s_motion_path_arc_len[0] = 0.0f;
    for (uint16_t i = 1U; i < safe_len; ++i) {
        float dx = s_motion_path_buffer[i].x - s_motion_path_buffer[i - 1U].x;
        float dy = s_motion_path_buffer[i].y - s_motion_path_buffer[i - 1U].y;
        float seg_len = 0.0f;
        arm_sqrt_f32(dx * dx + dy * dy, &seg_len); // 正确调用：传入指针接收结果
        s_motion_path_arc_len[i] = s_motion_path_arc_len[i - 1U] + seg_len;
    }

    s_motion_path_len = safe_len;
    s_motion_path_sequence = path_snapshot->sequence;
    s_last_projection_index = 0;
    s_projection_stale_count = TRACK_PROJECTION_STALE_LIMIT;

    if (current_robot_state != NULL) {
        PathProjectionResult projection = Motion_Find_Global_Projection(current_robot_state->global_fast_x_m,
                                                                        current_robot_state->global_fast_y_m);
        if (Motion_Projection_Is_Usable(&projection)) {
            s_progress_s_m = projection.progress_s_m;
            s_last_projection_index = projection.segment_index;
            s_projection_stale_count = 0U;
            /* Pick the faster initial travel direction (forward or reverse) right
               at path load so RETURN exits dead-ends immediately without a 180 spin. */
            Point2D look = Motion_Select_Lookahead_Point(s_progress_s_m);
            Point2D body = Motion_MapPoint_To_BodyFrame(current_robot_state, &look);
            float fwd_err = Motion_Abs(Motion_Compute_Heading_Error_For_Direction(&body, TRACK_DIRECTION_FORWARD));
            float rev_err = Motion_Abs(Motion_Compute_Heading_Error_For_Direction(&body, TRACK_DIRECTION_REVERSE));
            s_track_direction = (fwd_err > 95.0f && (rev_err + TRACK_DIRECTION_HYSTERESIS_DEG) < fwd_err)
                ? TRACK_DIRECTION_REVERSE : TRACK_DIRECTION_FORWARD;
        } else {
            s_progress_s_m = 0.0f;
            s_track_direction = TRACK_DIRECTION_FORWARD;
            (void)Motion_Apply_Linear_Slew(0.0f);
        }
    } else {
        s_progress_s_m = 0.0f;
        s_track_direction = TRACK_DIRECTION_FORWARD;
        (void)Motion_Apply_Linear_Slew(0.0f);
    }

}

static PathProjectionResult Motion_Project_On_Segment(const Point2D* p0,
                                                      const Point2D* p1,
                                                      float base_s,
                                                      float robot_x,
                                                      float robot_y,
                                                      int segment_index)
{
    PathProjectionResult result = {0};
    float vx = p1->x - p0->x;
    float vy = p1->y - p0->y;
    float seg_len_sq = vx * vx + vy * vy;

    if (seg_len_sq < (PATH_MIN_SEG_LEN_M * PATH_MIN_SEG_LEN_M)) {
        float dx0 = robot_x - p0->x;
        float dy0 = robot_y - p0->y;
        result.point = *p0;
        result.progress_s_m = base_s;
        result.dist_sq_m = dx0 * dx0 + dy0 * dy0;
        result.segment_index = segment_index;
        result.valid = true;
        return result;
    }

    float wx = robot_x - p0->x;
    float wy = robot_y - p0->y;
    float t = (wx * vx + wy * vy) / seg_len_sq;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    result.point.x = p0->x + t * vx;
    result.point.y = p0->y + t * vy;

    float dx = robot_x - result.point.x;
    float dy = robot_y - result.point.y;
    float seg_len = 0.0f;
    arm_sqrt_f32(seg_len_sq, &seg_len); // 正确调用：传入指针接收结果

    result.progress_s_m = base_s + (t * seg_len);
    result.dist_sq_m = dx * dx + dy * dy;
    result.segment_index = segment_index;
    result.valid = true;
    return result;
}

static PathProjectionResult Motion_Find_Local_Projection(float robot_x, float robot_y)
{
    PathProjectionResult best = {0};
    best.dist_sq_m = FLT_MAX;

    if (s_motion_path_len == 0U) {
        return best;
    }

    if (s_motion_path_len == 1U) {
        float dx = robot_x - s_motion_path_buffer[0].x;
        float dy = robot_y - s_motion_path_buffer[0].y;
        best.point = s_motion_path_buffer[0];
        best.progress_s_m = 0.0f;
        best.dist_sq_m = dx * dx + dy * dy;
        best.segment_index = 0;
        best.valid = true;
        return best;
    }

    int max_segment = (int)s_motion_path_len - 2;
    int start_idx = s_last_projection_index - PATH_SEARCH_BACK_WINDOW;
    int end_idx = s_last_projection_index + PATH_SEARCH_FORWARD_WINDOW;

    if (start_idx < 0) {
        start_idx = 0;
    }
    if (end_idx > max_segment) {
        end_idx = max_segment;
    }

    if (start_idx > end_idx) {
        start_idx = 0;
        end_idx = max_segment;
    }

    for (int i = start_idx; i <= end_idx; ++i) {
        PathProjectionResult candidate = Motion_Project_On_Segment(&s_motion_path_buffer[i],
                                                                   &s_motion_path_buffer[i + 1],
                                                                   s_motion_path_arc_len[i],
                                                                   robot_x,
                                                                   robot_y,
                                                                   i);
        if (candidate.valid && candidate.dist_sq_m < best.dist_sq_m) {
            best = candidate;
        }
    }

    if (!best.valid) {
        for (int i = 0; i <= max_segment; ++i) {
            PathProjectionResult candidate = Motion_Project_On_Segment(&s_motion_path_buffer[i],
                                                                       &s_motion_path_buffer[i + 1],
                                                                       s_motion_path_arc_len[i],
                                                                       robot_x,
                                                                       robot_y,
                                                                       i);
            if (candidate.valid && candidate.dist_sq_m < best.dist_sq_m) {
                best = candidate;
            }
        }
    }

    return best;
}

static PathProjectionResult Motion_Find_Global_Projection(float robot_x, float robot_y)
{
    PathProjectionResult best = {0};
    best.dist_sq_m = FLT_MAX;

    if (s_motion_path_len == 0U) {
        return best;
    }

    if (s_motion_path_len == 1U) {
        float dx = robot_x - s_motion_path_buffer[0].x;
        float dy = robot_y - s_motion_path_buffer[0].y;
        best.point = s_motion_path_buffer[0];
        best.progress_s_m = 0.0f;
        best.dist_sq_m = dx * dx + dy * dy;
        best.segment_index = 0;
        best.valid = true;
        return best;
    }

    int max_segment = (int)s_motion_path_len - 2;
    for (int i = 0; i <= max_segment; ++i) {
        PathProjectionResult candidate = Motion_Project_On_Segment(&s_motion_path_buffer[i],
                                                                   &s_motion_path_buffer[i + 1],
                                                                   s_motion_path_arc_len[i],
                                                                   robot_x,
                                                                   robot_y,
                                                                   i);
        if (candidate.valid && candidate.dist_sq_m < best.dist_sq_m) {
            best = candidate;
        }
    }

    return best;
}


void W4Noetic_Reset(void) { Motion_Reset_Runtime_Path(); }
void W4Noetic_SetGoalTol(float tol_m) {
    motion_goal_tol_m = (isfinite(tol_m) && tol_m >= w4_config.position_tol && tol_m <= 0.15f)
        ? tol_m : 0.0f;
}
void W4Noetic_Load(const Point2D *path,unsigned count,const W4Pose *pose) {
    RobotState_t r={pose->x_m,pose->y_m,pose->theta_rad};
    GlobalPathSnapshot p={path,(int)count,s_motion_path_sequence+1U};
    Motion_Reset_Runtime_Path();
    Motion_Load_New_Path(&p,&r);
}
void W4Noetic_Swap(const Point2D *path,unsigned count,const W4Pose *pose) {
    /* Seamless hot-swap during motion: preserve linear/yaw slew and direction. */
    float prev_v = s_track_last_linear_cmd_m_s;
    float prev_w = s_track_last_yaw_cmd_deg_s;
    int8_t prev_dir = s_track_direction;
    RobotState_t r={pose->x_m,pose->y_m,pose->theta_rad};
    GlobalPathSnapshot p={path,(int)count,s_motion_path_sequence+1U};
    Motion_Load_New_Path(&p,&r);
    s_track_last_linear_cmd_m_s = prev_v;
    s_track_last_yaw_cmd_deg_s = prev_w;
    s_track_direction = prev_dir;
}
W4NoeticCommand W4Noetic_Step(const W4Pose *pose,float speed,float dt) {
    W4NoeticCommand out={0};
    RobotState_t r={pose->x_m,pose->y_m,pose->theta_rad};
    motion_dt=dt; motion_speed_limit=speed;
    /* Scale yaw rate cap and heading gain smoothly with cruise speed so higher
       straight-line speeds turn crisply without dead-stopping at corners. */
    float max_w_rad=fminf(w4_config.max_w,fmaxf(1.5f,1.30f+3.2f*speed));
    motion_max_yaw_deg_s=max_w_rad*(180.0f/W4_PI);
    motion_heading_kp=fminf(3.6f,fmaxf(w4_config.heading_kp,2.2f+3.0f*speed));
    /* Scale straight-line lookahead with speed to prevent hunting above 0.18 m/s. */
    motion_lookahead=fmaxf(TRACK_LOOKAHEAD_DIST_M,0.10f+0.55f*speed);
    if(s_motion_path_len==0U) return out;
    PathProjectionResult p=Motion_Find_Local_Projection(pose->x_m,pose->y_m);
    if(!Motion_Projection_Is_Usable(&p)) {
        /* Try global projection before declaring projection stale (e.g. after hot-swap or turn). */
        PathProjectionResult g=Motion_Find_Global_Projection(pose->x_m,pose->y_m);
        if(Motion_Projection_Is_Usable(&g)) p=g;
    }
    if(!Motion_Projection_Is_Usable(&p)) {
        Motion_Mark_Projection_Stale();
        if(s_projection_stale_count < TRACK_PROJECTION_STALE_LIMIT) {
            /* Match upstream NoeticMaze: slew smoothly while waiting for projection/replan. */
            out.valid = true;
            out.reached = false;
            out.v = Motion_Apply_Linear_Slew(0.0f);
            out.w = 0.0f;
            out.index = (unsigned)s_last_projection_index;
            out.lookahead = s_motion_path_buffer[s_last_projection_index < (int)s_motion_path_len ? s_last_projection_index : (int)s_motion_path_len - 1];
        }
        return out;
    }
    s_projection_stale_count=0;
    if(p.progress_s_m>s_progress_s_m)
        s_progress_s_m=fminf(p.progress_s_m,s_progress_s_m+PATH_PROGRESS_MAX_STEP_M);
    /* Do not jump indices ahead of the bounded arc-length progress at U-turns. */
    while(s_last_projection_index+1<(int)s_motion_path_len-1 &&
          s_motion_path_arc_len[s_last_projection_index+1]<=s_progress_s_m)
        ++s_last_projection_index;
    TrackingCommand c=Motion_Build_Tracking_Command(&r);
    out.valid=c.valid; out.reached=c.goal_reached;
    out.v=c.linear_cmd_m_s; out.w=c.yaw_rate_cmd_deg_s*W4_PI/180.0f;
    out.lookahead=c.lookahead_point; out.index=(unsigned)s_last_projection_index;
    return out;
}
unsigned W4Noetic_Index(void) { return (unsigned)s_last_projection_index; }
bool W4Noetic_OffPath(void) { return s_projection_stale_count > 0U; }
#endif
