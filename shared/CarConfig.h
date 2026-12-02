#ifndef LINE_CAR_CONFIG_H
#define LINE_CAR_CONFIG_H

typedef enum
{
    WHEEL_LEFT,
    WHEEL_RIGHT,
    WHEEL_COUNT
} Wheel_t;

/* Motor-shaft pulses per revolution, before 4x decoding and gearing. */
#define CAR_LEFT_PPR              11.0f
#define CAR_LEFT_GEAR             30.0f
#define CAR_RIGHT_PPR             11.0f
#define CAR_RIGHT_GEAR            30.0f

/* Positive encoder counts and positive motor commands mean chassis forward. */
#define CAR_LEFT_ENCODER_SIGN     1
#define CAR_RIGHT_ENCODER_SIGN   (-1)
#ifdef LINECAR_10CH_4IN
/* Each bridge has two inputs. Select the one that receives forward PWM. */
#define CAR_LEFT_PWM_ON_IN1       1   /* 0 selects IN2. */
#define CAR_RIGHT_PWM_ON_IN3      0   /* 0 selects IN4. */
#else
#define CAR_LEFT_DIR_HIGH         1
#define CAR_RIGHT_DIR_HIGH        0
#endif

#define CAR_GRAY_LINE_VALUE       0u  /* Digital level over the calibrated line. */
#define CAR_GRAY_D1_ON_LEFT       1   /* Set to 0 if D1 is on the chassis right. */

#define CAR_CONTROL_HZ            100u
#define CAR_PWM_HZ                10000u
#define CAR_BASE_RPM              75.0f
#define CAR_STEER_GAIN_RPM        75.0f
#define CAR_ACCEL_RPM_PER_TICK    12.0f
#define CAR_SPEED_KP              3.0f
#define CAR_SPEED_KI              40.0f
#define CAR_SPEED_KD              0.0f
/* Speed-loop gains at full wheel-speed separation on the ten-channel car. */
#ifndef CAR_TURN_SPEED_KP
#define CAR_TURN_SPEED_KP         5.0f
#endif
#ifndef CAR_TURN_SPEED_KI
#define CAR_TURN_SPEED_KI         65.0f
#endif
#define CAR_FULL_TURN_SPLIT_RPM   125.0f
#define CAR_PWM_LIMIT             650u   /* 0..1000 corresponds to 0..100%. */

/* Ten-channel stable tracking. Speeds are output-wheel rpm. */
#define CAR_STRAIGHT_RPM          125.0f
#define CAR_CORNER_RPM             53.0f
#define CAR_WHEEL_MAX_RPM         148.0f
#define CAR_PURSUIT_GAIN            1.12f
#define CAR_TRACK_LEAD_S            0.070f
#define CAR_ARC_HISTORY_MM         32.0f /* Length behind the detector row used for steering. */
#define CAR_ARC_SAMPLE_MM           8.0f /* Travel between stored observations. */
#define CAR_MAX_LINE_WIDTH          5u   /* Maximum plausible contiguous detector count. */
#define CAR_WHEEL_DIAMETER_MM      65.0f
#define CAR_AXLE_TRACK_MM         145.0f /* Distance between the two wheel contact centres. */
#ifndef CAR_SENSOR_LEAD_MM
#define CAR_SENSOR_LEAD_MM         85.0f /* Driven axle to detector row, along the chassis. */
#endif
#ifndef CAR_SENSOR_PITCH_MM
#define CAR_SENSOR_PITCH_MM        12.0f /* Centre-to-centre spacing of adjacent detectors. */
#endif
#define CAR_GYRO_RIGHT_SIGN      (-1.0f) /* MPU Z up: clockwise / chassis-right is negative Z. */

/* H3/H4 course only. Actual speed is also limited by measured wheel headroom. */
#define CAR_H_STRAIGHT_RPM        210.0f
#define CAR_H_ARC_RPM             158.0f
#ifndef CAR_H_PWM_LIMIT
#define CAR_H_PWM_LIMIT           CAR_PWM_LIMIT
#endif
/* Select the braking and lateral-acceleration speed profile for higher output.
 * The board default remains the conservative 650-permille profile. */
#ifndef CAR_H_FAST_PLAN
#define CAR_H_FAST_PLAN (CAR_H_PWM_LIMIT >= 800)
#endif
#if CAR_H_PWM_LIMIT > 1000 || CAR_H_PWM_LIMIT < 1
#error H course PWM must be in permille (1..1000).
#endif

#define CAR_TEST_PWM              220u
#define CAR_TEST_TICKS            (CAR_CONTROL_HZ / 2u)
#define CAR_LINE_LOST_TICKS       (CAR_CONTROL_HZ * 50u / 1000u)
#define CAR_GRAY_TIMEOUT_TICKS    (CAR_CONTROL_HZ * 80u / 1000u)

#endif
