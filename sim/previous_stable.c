/* Previous ten-channel stable controller, frozen for desktop A/B replay only. */
#include "LineTracker.h"
#include "Grayscale.h"
#include "CarConfig.h"
#include <float.h>
#include <string.h>

static float Magnitude(float Value)
{
    return Value < 0.0f ? -Value : Value;
}

static float Limit(float Value, float Low, float High)
{
    if (Value < Low) return Low;
    if (Value > High) return High;
    return Value;
}

void LineTracker_Reset(LineTracker_t *Tracker, uint8_t PacePercent)
{
    memset(Tracker, 0, sizeof(*Tracker));
    Tracker->Pace = PacePercent * 0.01f;
    Tracker->CruiseRpm = CAR_CORNER_RPM * Tracker->Pace;
}

uint8_t LineTracker_Observe(LineTracker_t *Tracker, uint16_t OnLine, float *Position)
{
    const float Edge = (float)(GRAY_CHANNELS - 1u);
    float Expected = Tracker->HasPosition
        ? Tracker->FilteredPosition + Limit(0.02f * Tracker->PositionRate, -0.15f, 0.15f) : 0.0f;
    float BestCost = FLT_MAX, SecondCost = FLT_MAX, Best = 0.0f;
    uint8_t Index = 0u, BestWidth = 0u, Groups = 0u;
    uint8_t Accept;

    while (Index < GRAY_CHANNELS)
    {
        uint8_t Start, Width;
        float Centre, Cost;
        if ((OnLine & (1u << Index)) == 0u) { ++Index; continue; }
        Start = Index;
        do { ++Index; } while (Index < GRAY_CHANNELS && (OnLine & (1u << Index)) != 0u);
        Width = Index - Start;
        ++Groups;
        if (Width > CAR_MAX_LINE_WIDTH) continue;
        Centre = ((float)(Start + Index - 1u) - Edge) / Edge;
        if (!CAR_GRAY_D1_ON_LEFT) Centre = -Centre;
        Cost = Magnitude(Centre - Expected) + (Width == 1u ? 0.10f : 0.0f);
        if (Cost < BestCost)
        {
            SecondCost = BestCost;
            BestCost = Cost;
            Best = Centre;
            BestWidth = Width;
        }
        else if (Cost < SecondCost) SecondCost = Cost;
    }

    Tracker->Ambiguous = Groups > 1u || (Groups != 0u && BestWidth == 0u);
    Accept = BestWidth != 0u && SecondCost - BestCost > 0.055f;
    /* Require a repeated reading for a lone detector jumping across most of the bar. */
    if (Accept && BestWidth == 1u && Tracker->HasPosition && Magnitude(Best - Expected) > 0.66f)
    {
        Accept = Tracker->PendingJump && Magnitude(Best - Tracker->PendingPosition) < 0.25f;
        Tracker->PendingJump = !Accept;
        Tracker->PendingPosition = Best;
        if (!Accept) Tracker->Ambiguous = 1u;
    }
    else Tracker->PendingJump = 0u;

    if (!Accept)
    {
        if (Tracker->MissingTicks < CAR_LINE_LOST_TICKS) ++Tracker->MissingTicks;
        if (Tracker->MissingTicks >= CAR_LINE_LOST_TICKS) Tracker->HasPosition = 0u;
        *Position = 0.0f;
        return 0u;
    }

    if (!Tracker->HasPosition || Tracker->MissingTicks != 0u)
    {
        Tracker->FilteredPosition = Best;
        Tracker->PositionRate = 0.0f;
    }
    else
    {
        float Rate = Limit((Best - Tracker->LastPosition) * CAR_CONTROL_HZ, -14.0f, 14.0f);
        Tracker->PositionRate += 0.28f * (Rate - Tracker->PositionRate);
        Tracker->FilteredPosition += 0.67f * (Best - Tracker->FilteredPosition);
    }
    Tracker->LastPosition = Best;
    Tracker->HasPosition = 1u;
    Tracker->MissingTicks = 0u;
    *Position = Best;
    return 1u;
}

void LineTracker_Drive(LineTracker_t *Tracker, float LeftRpm, float RightRpm,
                       uint8_t GyroValid, float RightYawDps, float *LeftTarget, float *RightTarget)
{
    float CruiseGoal = CAR_CORNER_RPM * Tracker->Pace, Turn = Tracker->LastTurnRpm;
    float MeasuredTurn = 0.5f * (LeftRpm - RightRpm);
    float TurnLimit, WheelDifferential = 0.0f;
    if (Tracker->HasPosition && Tracker->MissingTicks == 0u)
    {
        float Error = Tracker->FilteredPosition + 0.065f * Tracker->PositionRate;
        float LateralMm = Error * (GRAY_CHANNELS - 1u) * 0.5f * CAR_SENSOR_PITCH_MM;
        float Severity = Limit(1.25f * Magnitude(Tracker->FilteredPosition) +
                               0.07f * Magnitude(Tracker->PositionRate), 0.0f, 1.0f);
        if (Tracker->Ambiguous && Severity < 0.75f) Severity = 0.75f;
        CruiseGoal += (CAR_STRAIGHT_RPM - CAR_CORNER_RPM) * Tracker->Pace * (1.0f - Severity);
        /* Pure pursuit: curved path through the observed point ahead of the axle.
         * Half the wheel rpm difference equals cruise rpm times trackWidth * y / r^2. */
        WheelDifferential = 1.28f * CAR_AXLE_TRACK_MM * LateralMm /
                            (CAR_SENSOR_LEAD_MM * CAR_SENSOR_LEAD_MM + LateralMm * LateralMm);
    }
    Tracker->CruiseRpm += Limit(CruiseGoal - Tracker->CruiseRpm, -3.5f, 0.8f);
    if (Tracker->HasPosition && Tracker->MissingTicks == 0u)
    {
        Turn = Tracker->CruiseRpm * WheelDifferential;
        Tracker->LastTurnRpm = Turn;
    }
    TurnLimit = Limit(CAR_WHEEL_MAX_RPM - Tracker->CruiseRpm, 0.0f, Tracker->CruiseRpm);
    Turn = Limit(Turn, -TurnLimit, TurnLimit);
    if (GyroValid)
    {
        /* yaw [deg/s] = (leftRPM - rightRPM) * 3 * wheel diameter / axle track. */
        float GyroTurn = RightYawDps * CAR_AXLE_TRACK_MM / (6.0f * CAR_WHEEL_DIAMETER_MM);
        MeasuredTurn += 0.70f * (GyroTurn - MeasuredTurn);
    }
    Turn += Limit(0.24f * (Turn - MeasuredTurn), -14.0f, 14.0f);
    Turn = Limit(Turn, -TurnLimit, TurnLimit);
    *LeftTarget = Tracker->CruiseRpm + Turn;
    *RightTarget = Tracker->CruiseRpm - Turn;
}
