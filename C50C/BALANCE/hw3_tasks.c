#include "hw3_tasks.h"
#include "balance_task.h"
#include "uartx_callback.h"
#include "stm32f4xx_usart.h"

/* Sign IDs shared with K210/final_vision.py. */
#define SIGN_CROSSWALK 1U
#define SIGN_DETOUR 2U
#define SIGN_SNAKE 3U
#define SIGN_SPEED_SLOW 4U
#define SIGN_LEFT 5U
#define SIGN_RIGHT 6U
#define SIGN_LANE_LEFT 7U
#define SIGN_PARK 8U
#define SIGN_SPEED_NORMAL 9U
#define SIGN_STOP 10U
#define SIGN_STRAIGHT 11U
#define SIGN_YIELD 12U
#define LIGHT_RED 1U
#define LIGHT_YELLOW 2U
#define LIGHT_GREEN 3U

#define CTRL_HZ 100.0f
#define RAD_TO_DEG 57.2957795f
#define LINK_TIMEOUT_TICKS 100U /* 100 x 10ms = 1s */
#define SENSOR_TIMEOUT LINK_TIMEOUT_TICKS
#define CAMERA_TIMEOUT LINK_TIMEOUT_TICKS
#define SIGN_FRESH_TICKS CAMERA_TIMEOUT /* Keep the last result until the camera link expires. */
#define OBSTACLE_MM 100U
#define CLEAR_MM 150U
#define MAX_ACTION_TICKS 1500U
#define SIGN_CONFIRM_TICKS 100U
#define SIGN_GAP_TICKS 20U
#define SIGN_REARM_TICKS 100U /* Require 1s of visible absence after the task. */
#define YIELD_SLOW_TICKS 50U
#define YIELD_NORMAL_TICKS 100U
#define BOOT_CHECK_TICKS 100U
#define BOOT_WAIT_TICKS 800U
#define EDGE_CORRECTION 0.14f
#define NORMAL_DRIVE_SPEED 0.15f
#define SLOW_DRIVE_SPEED 0.08f
#define TEST_DRIVE_SPEED 0.12f
/* Distance after a confirmed turn sign, before starting the 90-degree turn. */
#define TURN_APPROACH_METERS 0.10f
#define SIGN_PAUSE_TICKS 50U /* 50 x 10ms = 0.5 seconds, excluding safety holds. */
/* On this chassis -Vy is left; the servo's -45 degree sector faces left. */
#define LEFT_VY (-0.10f)

enum {
    ST_WAIT, ST_FOLLOW, ST_HOLD,
    ST_CROSS_LEFT, ST_CROSS_RIGHT, ST_CROSS_CENTER, ST_CROSS_GO,
    ST_DETOUR_LEFT, ST_DETOUR_FAST, ST_DETOUR_SLOW, ST_DETOUR_RIGHT,
    ST_SNAKE, ST_TURN_LEFT, ST_TURN_RIGHT,
    ST_LANE_LEFT, ST_LANE_GO, ST_PARK_BACK, ST_PARK_RIGHT,
    ST_STOP_SIGN, ST_PARKED, ST_ERROR, ST_STRAIGHT_GO, ST_YIELD,
    ST_APPROACH, ST_BOOT, ST_LEFT_ADVANCE, ST_RIGHT_ADVANCE, ST_SIGN_PAUSE
};

static uint8_t state = ST_BOOT, resume_state = ST_FOLLOW;
static uint8_t test_mode, sign_latched, sign_clear_ticks, slow_zone, red_latched;
static uint8_t light_id, sign_id, line_valid, lane_flags, center_blocked;
static uint8_t stop_bar, visible_edges, pending_sign, sign_gap_ticks;
static uint8_t camera_mode, camera_serial, command_token, command_mode;
static uint8_t camera_sign_visible, camera_sign_confirmed;
static uint8_t command_pos, command_spacing;
static uint16_t sign_ticks, boot_ticks;
static uint8_t sector_valid[3], sector_blocked[3], sector_clear[3];
static uint16_t sector_age[3], serial_age, camera_age;
static uint16_t action_ticks;
static uint32_t last_sequence, elapsed_ticks;
static const u8 *last_stop_reason = (const u8 *)"";
static uint16_t last_stop_age = 0xFFFFU;
static void RecordStopReason(void);
static float yaw_deg, action_yaw, maneuver_yaw, action_x, action_y;
static float trip_m;

static float AbsF(float x) { return x < 0.0f ? -x : x; }
static float Clamp(float x, float lo, float hi)
{ return x < lo ? lo : (x > hi ? hi : x); }
static float Angle(float x)
{
    while(x > 180.0f) x -= 360.0f;
    while(x < -180.0f) x += 360.0f;
    return x;
}
static void Stop(void)
{
    robot_control.Vx = 0.0f;
    robot_control.Vy = 0.0f;
    robot_control.Vz = 0.0f;
}
static void Move(float vx, float vy, float vz)
{
    robot_control.Vx = vx;
    robot_control.Vy = vy;
    robot_control.Vz = vz;
}
static void Enter(uint8_t next)
{
    if(test_mode && next == ST_PARKED) next=ST_FOLLOW;
    state = next;
    action_ticks = 0;
    action_x = 0.0f;
    action_y = 0.0f;
    action_yaw = yaw_deg;
    Stop();
}
static uint8_t IsTravelState(uint8_t s)
{
    return s != ST_BOOT && s != ST_WAIT && s != ST_HOLD && s != ST_PARKED && s != ST_ERROR;
}
static uint8_t SideClear(uint8_t side)
{
    return sector_valid[side] && sector_age[side] < 130U &&
           !sector_blocked[side];
}
static uint8_t DashedSide(uint8_t side)
{
    return (lane_flags & (side == 0U ? 4U : 8U)) != 0U;
}
static uint8_t CanContinue(void)
{
    return serial_age < SENSOR_TIMEOUT && camera_age < CAMERA_TIMEOUT &&
           !red_latched && !center_blocked;
}
static void ReadSensors(void)
{
    C10B_Recvmsg rx;
    uint32_t sequence = C10B_GetSnapshot(&rx);
    uint8_t i, sector, incoming_serial;
    float arm = robot.HardwareParam.AxleSpacing + robot.HardwareParam.WheelSpacing;
    for(i=0;i<3;i++) if(sector_age[i]<0xFFFFU) sector_age[i]++;
    if(serial_age<0xFFFFU) serial_age++;
    if(camera_age<0xFFFFU) camera_age++;

    if(sequence != last_sequence)
    {
        last_sequence = sequence;
        serial_age = 0;
        yaw_deg = (float)rx.yaw_cdeg / 100.0f;
        if(rx.k210_alive && (rx.k210_cx & 0xC000U) == 0x4000U &&
           (rx.k210_cx & 0x007FU) < 80U && ((rx.k210_cx >> 7) & 3U) <= 1U)
        {
            incoming_serial = (uint8_t)((rx.k210_cx >> 9) & 31U);
            if(camera_age == 0xFFFFU || incoming_serial != camera_serial)
            {
                camera_serial = incoming_serial;
                camera_age = 0;
            }
            camera_mode = (uint8_t)((rx.k210_cx >> 7) & 3U);
            lane_flags = (uint8_t)(rx.k210_size >> 12);
            stop_bar = (rx.k210_size & 0x0800U) != 0U;
            visible_edges = (uint8_t)((rx.k210_size >> 9) & 3U);
            line_valid = (lane_flags & 3U) == 3U &&
                         (rx.k210_size & 0x01FFU) >= 60U;
            sign_id = rx.sign_id;
            camera_sign_confirmed = (rx.k210_cx & 0x007FU) == 41U && sign_id != 0U;
            /* Format 41 separates an unconfirmed visible card from no card. */
            camera_sign_visible = (rx.k210_cx & 0x007FU) == 41U ?
                ((rx.k210_size & 0x0100U) != 0U) : (sign_id != 0U);
            light_id = rx.light_id;
            if(light_id == LIGHT_RED) red_latched = 1;
            if(light_id == LIGHT_GREEN) red_latched = 0;
        }
        else
        {
            camera_age = 0xFFFFU;
            line_valid = 0;
            lane_flags = 0;
            stop_bar = 0;
            visible_edges = 0;
            sign_id = 0;
            camera_sign_visible = camera_sign_confirmed = 0;
        }

        sector = 1U; /* Physical sensor is fixed forward. */
        sector_age[sector] = 0;
        /* A valid frame with no echo is an open sector; a lost serial link is not. */
        sector_valid[sector] = 1;
        if(rx.sonar_valid && rx.distance > 0U && rx.distance <= 4000U)
        {
            if(rx.distance < OBSTACLE_MM)
            {
                sector_blocked[sector] = 1;
                sector_clear[sector] = 0;
            }
            else if(rx.distance > CLEAR_MM)
            {
                if(sector_clear[sector] < 2U) sector_clear[sector]++;
                if(sector_clear[sector] >= 2U) sector_blocked[sector] = 0;
            }
            else sector_clear[sector] = 0;
        }
        else
        {
            if(sector_clear[sector] < 3U) sector_clear[sector]++;
            if(sector_clear[sector] >= 3U) sector_blocked[sector] = 0;
        }
    }
    else if(arm > 0.01f)
    {
        yaw_deg = Angle(yaw_deg +
            (robot.MOTOR_C.Encoder + robot.MOTOR_D.Encoder -
             robot.MOTOR_A.Encoder - robot.MOTOR_B.Encoder) *
             RAD_TO_DEG / (4.0f * arm * CTRL_HZ));
    }
    center_blocked = sector_blocked[1] || !sector_valid[1] ||
                     sector_age[1] >= 130U;
}
static void UpdateDistance(void)
{
    float a=robot.MOTOR_A.Encoder, b=robot.MOTOR_B.Encoder;
    float c=robot.MOTOR_C.Encoder, d=robot.MOTOR_D.Encoder;
    float dx=(a+b+c+d)/(4.0f*CTRL_HZ);
    float dy=(a-b+c-d)/(4.0f*CTRL_HZ);
    if(AbsF(dx)<0.03f) action_x += AbsF(dx);
    if(AbsF(dy)<0.03f) action_y += AbsF(dy);
    if(IsTravelState(state) && AbsF(dx)<0.03f) trip_m += AbsF(dx);
}
static uint8_t Forward(float meters, float speed, uint8_t next)
{
    if(action_x >= meters) { Enter(next); return 1; }
    if(speed > 0.0f && !line_valid) { Stop(); return 0; }
    Move(speed,0.0f,0.0f);
    return 0;
}
static uint8_t Shift(float meters, float speed, uint8_t next)
{
    uint8_t side = speed > 0.0f ? 2U : 0U;
    if(!line_valid || !SideClear(side) || !DashedSide(side))
    { Stop(); return 0; }
    if(action_y >= meters) { Enter(next); return 1; }
    Move(0.0f,speed,0.0f);
    return 0;
}
static uint8_t TurnTo(float target, uint8_t next)
{
    float error=Angle(target-yaw_deg);
    if(AbsF(error)<4.0f) { Enter(next); return 1; }
    Move(0.0f,0.0f,Clamp(error*0.012f,-0.30f,0.30f));
    return 0;
}

void Hw3_Task_Init(void)
{
    uint8_t i;
    state=ST_BOOT; resume_state=ST_FOLLOW;
    test_mode=sign_latched=sign_clear_ticks=slow_zone=red_latched=0;
    light_id=sign_id=line_valid=lane_flags=center_blocked=0;
    stop_bar=visible_edges=pending_sign=sign_gap_ticks=0;
    camera_mode=camera_serial=command_token=command_mode=0;
    camera_sign_visible=camera_sign_confirmed=0;
    command_pos=command_spacing=0;
    sign_ticks=boot_ticks=0;
    serial_age=camera_age=0xFFFFU;
    action_ticks=0;
    last_sequence=elapsed_ticks=0;
    last_stop_reason=(const u8 *)"";
    last_stop_age=0xFFFFU;
    yaw_deg=action_yaw=maneuver_yaw=action_x=action_y=trip_m=0.0f;
    for(i=0;i<3;i++)
    { sector_valid[i]=sector_blocked[i]=sector_clear[i]=0; sector_age[i]=0xFFFFU; }
    Stop();
}
static void SelectMode(uint8_t testing)
{
    test_mode=testing;
    command_mode=testing;
    command_token=(command_token+1U)&31U;
    sign_latched=sign_clear_ticks=pending_sign=sign_gap_ticks=slow_zone=0;
    sign_ticks=0;
    Enter(ST_FOLLOW);
}

void Hw3_RequestStart(void) { SelectMode(0U); }
void Hw3_RequestTest(void) { SelectMode(1U); }

static uint8_t ActiveSignForCamera(void)
{
    uint8_t active = state == ST_HOLD ? resume_state : state;
    if(active == ST_SIGN_PAUSE) return pending_sign;
    if(active == ST_LEFT_ADVANCE || active == ST_TURN_LEFT) return SIGN_LEFT;
    if(active == ST_RIGHT_ADVANCE || active == ST_TURN_RIGHT) return SIGN_RIGHT;
    if(active == ST_STOP_SIGN) return SIGN_STOP;
    if(active == ST_STRAIGHT_GO) return SIGN_STRAIGHT;
    if(active == ST_YIELD) return SIGN_YIELD;
    return 0U;
}
static void ServiceCameraCommand(void)
{
    static uint8_t frame[5];
    if(command_spacing) { command_spacing--; return; }
    if(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET) return;
    if(command_pos == 0U)
    {
        frame[0]=0xA6U;
        frame[1]=command_token;
        frame[2]=command_mode;
        frame[3]=ActiveSignForCamera();
        frame[4]=frame[0]^frame[1]^frame[2]^frame[3];
    }
    USART_SendData(USART2, frame[command_pos++]);
    if(command_pos == sizeof(frame)) { command_pos=0; command_spacing=5U; }
}

static uint8_t RoadStop(void)
{
    return stop_bar;
}

static void DefaultDrive(float speed)
{
    if(RoadStop()) { Stop(); return; }
    if(visible_edges == 1U) Move(speed,0.0f,-EDGE_CORRECTION);
    else if(visible_edges == 2U) Move(speed,0.0f,EDGE_CORRECTION);
    else Move(speed,0.0f,0.0f);
}

/* Only forward sign phases use road steering; rotation keeps its yaw target. */
static uint8_t IsForwardSignState(uint8_t s)
{
    return s == ST_LEFT_ADVANCE || s == ST_RIGHT_ADVANCE ||
           s == ST_STRAIGHT_GO || s == ST_YIELD;
}
static void DriveSignForward(float speed)
{
    float turn = Clamp(Angle(action_yaw-yaw_deg)*0.012f,-0.20f,0.20f);
    if(visible_edges == 1U) turn = -EDGE_CORRECTION;
    else if(visible_edges == 2U) turn = EDGE_CORRECTION;
    Move(speed,0.0f,turn);
}

void Exp_Control_10ms(void)
{
    float speed;
    uint8_t current_sign;
    uint16_t required_sign_ticks;
    ReadSensors();
    ServiceCameraCommand();
    UpdateDistance();
    RecordStopReason();
    if(state != ST_BOOT && state != ST_WAIT && state != ST_PARKED) elapsed_ticks++;

    if(state == ST_BOOT)
    {
        if(++boot_ticks > BOOT_WAIT_TICKS || action_ticks >= BOOT_CHECK_TICKS)
        { Enter(ST_WAIT); return; }
        if(robot_control.FlagStop || robot_check.errorflag ||
           serial_age >= SENSOR_TIMEOUT || center_blocked || red_latched)
        {
            if(action_ticks) Enter(ST_WAIT);
            else Stop();
            return;
        }
        action_ticks++;
        Move(0.10f,0.0f,0.0f);
        return;
    }

    if(robot_control.FlagStop || robot_check.errorflag)
    { Stop(); return; }
    if(state == ST_WAIT)
    {
        Stop();
        return;
    }
    if(state == ST_ERROR || state == ST_PARKED) { Stop(); return; }
    if(!CanContinue())
    {
        sign_clear_ticks=0;
        if(state != ST_HOLD) { resume_state=state; state=ST_HOLD; }
        Stop();
        return;
    }
    if(state == ST_HOLD) state=resume_state;
    /* Latch the card event, not only its class. Label flicker cannot start a new task. */
    if(sign_latched)
    {
        if(state == ST_FOLLOW && !camera_sign_visible)
        {
            if(sign_clear_ticks < SIGN_REARM_TICKS) sign_clear_ticks++;
            if(sign_clear_ticks >= SIGN_REARM_TICKS)
            { sign_latched=0; sign_clear_ticks=0; }
        }
        else sign_clear_ticks=0;
    }


    speed=test_mode ? TEST_DRIVE_SPEED :
                     (slow_zone || light_id == LIGHT_YELLOW ? SLOW_DRIVE_SPEED : NORMAL_DRIVE_SPEED);
    current_sign = camera_mode == command_mode && camera_age < SIGN_FRESH_TICKS ? sign_id : 0U;
    required_sign_ticks = camera_sign_confirmed ? 1U : SIGN_CONFIRM_TICKS;
    if(state == ST_FOLLOW || state == ST_APPROACH)
    {
        if(current_sign != 0U && sign_latched == 0U)
        {
            sign_clear_ticks=0;
            if(current_sign != pending_sign)
            {
                pending_sign=current_sign;
                sign_ticks=0;
                Enter(ST_APPROACH);
            }
            sign_gap_ticks=0;
            if(sign_ticks < required_sign_ticks) sign_ticks++;
        }
        else
        {
            /* Only the explicit visibility-based rearm above clears the latch. */
            if(pending_sign && ++sign_gap_ticks > SIGN_GAP_TICKS)
            {
                pending_sign=0;
                sign_ticks=0;
                Enter(ST_FOLLOW);
            }
        }
        if(sign_ticks < required_sign_ticks || !pending_sign)
        {
            DefaultDrive(speed);
            return;
        }
    }
    if(state == ST_APPROACH)
    {
        sign_latched=pending_sign;
        sign_clear_ticks=sign_gap_ticks=0;
        sign_ticks=0;
        /* Lock pending_sign; new detections cannot replace it during this pause. */
        Enter(ST_SIGN_PAUSE);
        return;
    }
    if(state == ST_SIGN_PAUSE)
    {
        Stop();
        if(++action_ticks < SIGN_PAUSE_TICKS) return;
        switch(pending_sign)
        {
            case SIGN_CROSSWALK: Enter(ST_CROSS_LEFT); maneuver_yaw=yaw_deg; break;
            case SIGN_DETOUR: Enter(ST_DETOUR_LEFT); break;
            case SIGN_SNAKE: Enter(ST_SNAKE); break;
            case SIGN_SPEED_SLOW: slow_zone=1; Enter(ST_FOLLOW); break;
            case SIGN_SPEED_NORMAL: slow_zone=0; Enter(ST_FOLLOW); break;
            case SIGN_LEFT: Enter(ST_LEFT_ADVANCE); break;
            case SIGN_RIGHT: Enter(ST_RIGHT_ADVANCE); break;
            case SIGN_LANE_LEFT: Enter(ST_LANE_LEFT); break;
            case SIGN_PARK: Enter(ST_PARK_BACK); break;
            case SIGN_STOP: Enter(ST_STOP_SIGN); break;
            case SIGN_STRAIGHT: Enter(ST_STRAIGHT_GO); break;
            case SIGN_YIELD: Enter(ST_YIELD); break;
            default: Enter(ST_ERROR); break;
        }
        pending_sign=0;
        return;
    }
    /* Pause the active maneuver without replacing it or advancing its timer. */
    if(IsForwardSignState(state) && RoadStop()) { Stop(); return; }
    if(++action_ticks > MAX_ACTION_TICKS)
    { Enter(ST_ERROR); return; }
    switch(state)
    {
        case ST_CROSS_LEFT:
            TurnTo(Angle(maneuver_yaw+10.0f),ST_CROSS_RIGHT);
            break;
        case ST_CROSS_RIGHT:
            TurnTo(Angle(maneuver_yaw-10.0f),ST_CROSS_CENTER);
            break;
        case ST_CROSS_CENTER: TurnTo(maneuver_yaw,ST_CROSS_GO); break;
        case ST_CROSS_GO: Forward(0.40f,0.08f,ST_FOLLOW); break;
        case ST_DETOUR_LEFT: Shift(0.25f,LEFT_VY,ST_DETOUR_FAST); break;
        case ST_DETOUR_FAST: Forward(0.60f,0.22f,ST_DETOUR_SLOW); break;
        case ST_DETOUR_SLOW: Forward(0.25f,0.08f,ST_DETOUR_RIGHT); break;
        case ST_DETOUR_RIGHT: Shift(0.25f,-LEFT_VY,ST_FOLLOW); break;
        case ST_SNAKE:
            if(action_x>=1.20f) Enter(ST_FOLLOW);
            else if(line_valid && SideClear(((action_ticks/40U)%2U) ? 2U : 0U))
                Move(0.10f,((action_ticks/40U)%2U) ? 0.07f : -0.07f,0.0f);
            else Stop();
            break;
        case ST_LEFT_ADVANCE:
            if(action_x >= TURN_APPROACH_METERS) Enter(ST_TURN_LEFT);
            else DriveSignForward(speed);
            break;
        case ST_RIGHT_ADVANCE:
            if(action_x >= TURN_APPROACH_METERS) Enter(ST_TURN_RIGHT);
            else DriveSignForward(speed);
            break;
        case ST_TURN_LEFT: TurnTo(Angle(action_yaw+90.0f),ST_FOLLOW); break;
        case ST_TURN_RIGHT: TurnTo(Angle(action_yaw-90.0f),ST_FOLLOW); break;
        case ST_LANE_LEFT: Shift(0.25f,LEFT_VY,ST_LANE_GO); break;
        case ST_LANE_GO: Forward(0.50f,0.12f,ST_FOLLOW); break;
        case ST_PARK_BACK: Forward(0.40f,-0.08f,ST_PARK_RIGHT); break;
        case ST_PARK_RIGHT: Shift(0.25f,0.08f,ST_PARKED); break;
        case ST_STOP_SIGN:
            Stop();
            if(action_ticks>=150U) Enter(ST_FOLLOW);
            break;
        case ST_STRAIGHT_GO:
            if(action_x >= 0.50f) Enter(ST_FOLLOW);
            else DriveSignForward(0.10f);
            break;
        case ST_YIELD:
            if(action_ticks > YIELD_SLOW_TICKS + YIELD_NORMAL_TICKS) Enter(ST_FOLLOW);
            else DriveSignForward(action_ticks <= YIELD_SLOW_TICKS ? 0.08f : 0.15f);
            break;
        default: Enter(ST_ERROR); break;
    }
}

const u8 *Hw3_GetStopReason(void)
{
    if(robot_check.errorflag) return (const u8 *)"STOP: HW ERROR";
    if(robot_control.FlagStop) return (const u8 *)"STOP: SAFE";
    if(state == ST_WAIT) return (const u8 *)"STOP: WAIT USER";
    if(state == ST_ERROR) return (const u8 *)"STOP: TASK ERROR";
    if(state == ST_PARKED) return (const u8 *)"STOP: PARKED";
    if(serial_age >= SENSOR_TIMEOUT) return (const u8 *)"STOP: C10B LINK";
    if(state != ST_BOOT && camera_age >= CAMERA_TIMEOUT) return (const u8 *)"STOP: CAMERA";
    if(red_latched) return (const u8 *)"STOP: RED";
    if(!sector_valid[1] || sector_age[1] >= 130U)
        return (const u8 *)"STOP: SONAR OLD";
    if(center_blocked) return (const u8 *)"STOP: OBSTACLE";
    if((state == ST_FOLLOW || state == ST_APPROACH || state == ST_BOOT || IsForwardSignState(state)) && RoadStop())
        return (const u8 *)"STOP: BLACK BAR";
    if(state == ST_BOOT) return (const u8 *)"RUN: SELF TEST";
    if(state == ST_SIGN_PAUSE) return (const u8 *)"STOP: SIGN WAIT";
    if(state == ST_STOP_SIGN) return (const u8 *)"STOP: STOP SIGN";
    if(AbsF(robot_control.Vx)+AbsF(robot_control.Vy)+AbsF(robot_control.Vz)<0.001f)
        return (const u8 *)"STOP: TASK WAIT";
    if(visible_edges == 1U && state == ST_FOLLOW) return (const u8 *)"RUN: RIGHT";
    if(visible_edges == 2U && state == ST_FOLLOW) return (const u8 *)"RUN: LEFT";
    return (const u8 *)"RUN";
}

static void RecordStopReason(void)
{
    const u8 *reason = Hw3_GetStopReason();
    if(last_stop_age < 0xFFFFU) last_stop_age++;
    if(reason[0]=='S' && reason[1]=='T' && reason[2]=='O' && reason[3]=='P')
    {
        last_stop_reason=reason;
        last_stop_age=0;
    }
}
const u8 *Hw3_GetLastStopReason(void)
{
    return last_stop_age < 200U ? last_stop_reason : (const u8 *)"";
}

float Hw3_GetTripDistance(void) { return trip_m; }
float Hw3_GetAverageSpeed(void)
{ return elapsed_ticks ? trip_m*CTRL_HZ/(float)elapsed_ticks : 0.0f; }
float Hw3_GetCurrentYaw(void) { return yaw_deg; }
const u8 *Hw3_GetStateText(void)
{
    static const u8 *names[]={"WAIT","LINE","HOLD",
        "XL","XR","XC","XGO","DL","DF","DS","DR","SNAK",
        "LEFT","RGHT","LL","LGO","BACK","PR","STOP","PARK","ERR",
        "GO","YIELD","APPR","CHK","LADV","RADV","PAUS"};
    if(state != ST_WAIT)
    {
        if(robot_control.FlagStop || robot_check.errorflag) return (const u8 *)"SAFE";
        if(serial_age >= SENSOR_TIMEOUT) return (const u8 *)"LINK";
        if(camera_age >= CAMERA_TIMEOUT) return (const u8 *)"CAM";
        if(red_latched) return (const u8 *)"RED";
        if(center_blocked) return (const u8 *)"OBS";
    }
    if((state == ST_FOLLOW || state == ST_APPROACH || state == ST_BOOT || IsForwardSignState(state)) && RoadStop())
        return (const u8 *)"BAR";
    if(state != ST_WAIT && camera_mode != command_mode) return (const u8 *)"SYNC";
    if(test_mode && state == ST_FOLLOW) return (const u8 *)"TEST";
    if(test_mode && state == ST_APPROACH) return (const u8 *)"READ";
    if(state == ST_LEFT_ADVANCE || state == ST_RIGHT_ADVANCE ||
       state == ST_TURN_LEFT || state == ST_TURN_RIGHT)
    {
        static u8 progress[] = "L 00/10";
        uint8_t turning = state == ST_TURN_LEFT || state == ST_TURN_RIGHT;
        unsigned int value = (unsigned int)Clamp(turning ?
            AbsF(Angle(yaw_deg-action_yaw)) : action_x*100.0f,0.0f,99.0f);
        progress[0] = (state == ST_LEFT_ADVANCE || state == ST_TURN_LEFT) ? 'L' : 'R';
        progress[2] = (u8)('0'+value/10U);
        progress[3] = (u8)('0'+value%10U);
        progress[5] = turning ? '9' : '1';
        return progress;
    }
    return names[state < sizeof(names)/sizeof(names[0]) ? state : ST_ERROR];
}
