#include "LineTracker.h"
#include "Grayscale.h"
#include "CarConfig.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define WIDE_GROUP_CHANNELS 4u
#define ARC_MAX_AGE_TICKS   (CAR_CONTROL_HZ * 3u / 10u)
#define WHEEL_MM_PER_TICK_PER_RPM (3.14159265f * CAR_WHEEL_DIAMETER_MM / (60.0f * CAR_CONTROL_HZ))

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
    Tracker->Pattern=OnLine;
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
        /* Two stripes can touch and light a single wide group. Keep the last
         * position inside the interval that could still cover a two-detector stripe. */
        if (Width >= WIDE_GROUP_CHANNELS && Tracker->HasPosition)
        {
            float Radius = ((float)Width - 2.0f) / Edge;
            Centre = Limit(Tracker->FilteredPosition, Centre - Radius, Centre + Radius);
        }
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

    Tracker->Ambiguous = Groups > 1u || BestWidth >= WIDE_GROUP_CHANNELS ||
                         (Groups != 0u && BestWidth == 0u);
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
    if (!Tracker->Ambiguous && Tracker->RecentGood<16u) ++Tracker->RecentGood;
    Tracker->GapTravel=0; Tracker->GapYaw=0; Tracker->GapAge=0; Tracker->Bridge=0;
    Tracker->LastPosition = Best;
    Tracker->HasPosition = 1u;
    Tracker->MissingTicks = 0u;
    *Position = Best;
    return 1u;
}

/* Points are expressed in the current axle frame, forward and right positive.
 * A circle tangent to the chassis at the axle satisfies 2*y = curvature*(x*x+y*y).
 * Adding those equations gives less weight to short, noisy lookahead distances. */
static float ArcTurnRatio(LineTracker_t *Tracker, float TravelMm, float YawRad)
{
    const float Lead = CAR_SENSOR_LEAD_MM;
    const float Span = (GRAY_CHANNELS - 1u) * 0.5f * CAR_SENSOR_PITCH_MM;
    float Seen = Span * Tracker->FilteredPosition;
    float Ahead = Seen + Span * CAR_TRACK_LEAD_S * Tracker->PositionRate;
    float SumY = Ahead, SumRadius2 = Lead * Lead + Ahead * Ahead;
    uint8_t Read, Kept = 0u;

    if (Tracker->Ambiguous || Magnitude(YawRad) > 0.16f || TravelMm < 0.0f ||
        TravelMm > 2.0f * CAR_WHEEL_MAX_RPM * WHEEL_MM_PER_TICK_PER_RPM)
    {
        Tracker->PointCount = 0u;
        Tracker->TravelSinceSampleMm = 0.0f;
    }
    else
    {
        float Yaw2 = YawRad * YawRad;
        float Sinc = 1.0f - Yaw2 / 6.0f;
        float Sin = YawRad * Sinc, Cos = 1.0f - 0.5f * Yaw2;
        float Dx = TravelMm * Sinc, Dy = 0.5f * TravelMm * YawRad;
        for (Read = 0u; Read < Tracker->PointCount; ++Read)
        {
            LinePoint_t Point = Tracker->Points[Read];
            float X = Cos * Point.ForwardMm + Sin * Point.RightMm - Dx;
            float Y = Cos * Point.RightMm - Sin * Point.ForwardMm + Dy;
            if (++Point.AgeTicks > ARC_MAX_AGE_TICKS || X < Lead - CAR_ARC_HISTORY_MM ||
                X > Lead + 0.5f * CAR_ARC_SAMPLE_MM) continue;
            Point.ForwardMm = X;
            Point.RightMm = Y;
            Tracker->Points[Kept++] = Point;
            SumY += Y;
            SumRadius2 += X * X + Y * Y;
        }
        Tracker->TravelSinceSampleMm += TravelMm;
        if (Kept == 0u || Tracker->TravelSinceSampleMm >= CAR_ARC_SAMPLE_MM)
        {
            if (Kept == LINE_ARC_POINTS)
            {
                --Kept;
                memmove(Tracker->Points, Tracker->Points + 1, Kept * sizeof(LinePoint_t));
            }
            Tracker->Points[Kept].ForwardMm = Lead;
            Tracker->Points[Kept].RightMm = Seen; /* Store only the measured position. */
            Tracker->Points[Kept++].AgeTicks = 0u;
            Tracker->TravelSinceSampleMm = 0.0f;
        }
        Tracker->PointCount = Kept;
    }
    {
        float Gain = 1.25f * CAR_AXLE_TRACK_MM;
        float Arc = Gain * SumY / SumRadius2;
        float Direct = Gain * Ahead / (Lead * Lead + Ahead * Ahead);
        /* A sudden bend reversal makes the older arc a poor predictor. */
        float Difference = Direct - Arc;
        float Blend = Limit(1.5f * Magnitude(Difference), 0.0f, 1.0f);
        return Arc + Blend * Difference;
    }
}

/* Move a bounded distance on the incoming tangent through a broad crossing.
 * A completely blank row uses a separate, shorter budget. Confirmed motion
 * and earlier narrow-stripe samples are required for either case. */
uint8_t LineTracker_Bridge(LineTracker_t *t,float left,float right)
{
    if (t->RecentGood<3u || t->GapAge>= 45u) return 0;
    float travel=(left+right)*.5f*WHEEL_MM_PER_TICK_PER_RPM;
    if (travel<.45f) return 0;
    if (!t->GapAge) t->GapRatio=t->LastTurnRpm/fmaxf(15,t->CruiseRpm);
    ++t->GapAge; t->GapTravel+=travel;
    unsigned hits=0;
    for (unsigned bits=t->Pattern;bits;bits&=bits-1u) ++hits;
    if (hits>=5u && t->Ambiguous) t->Bridge=2u;
    else if (!t->Bridge) t->Bridge=1u;
    float limit=t->Bridge==2u ? 115.0f : 80.0f;
    return t->GapTravel<=limit;
}

void LineTracker_Drive(LineTracker_t *Tracker, float LeftRpm, float RightRpm,
                       uint8_t GyroValid, float RightYawDps, float *LeftTarget, float *RightTarget)
{
    float CruiseGoal = CAR_CORNER_RPM * Tracker->Pace, Ratio = 0.0f;
    float MeasuredTurn = 0.5f * (LeftRpm - RightRpm);
    float Turn, Centre, Outer;
    uint8_t Visible = Tracker->HasPosition && Tracker->MissingTicks == 0u;
    if (GyroValid)
    {
        float GyroTurn = RightYawDps * CAR_AXLE_TRACK_MM / (6.0f * CAR_WHEEL_DIAMETER_MM);
        MeasuredTurn += 0.70f * (GyroTurn - MeasuredTurn);
    }
    if (Visible)
    {
        float TravelMm = 0.5f * (LeftRpm + RightRpm) * WHEEL_MM_PER_TICK_PER_RPM;
        float YawRad = 2.0f * MeasuredTurn * WHEEL_MM_PER_TICK_PER_RPM / CAR_AXLE_TRACK_MM;
        float Severity = Limit(0.55f * Magnitude(Tracker->FilteredPosition) +
                               0.025f * Magnitude(Tracker->PositionRate), 0.0f, 1.0f);
        if (Tracker->Ambiguous && Severity < 0.75f) Severity = 0.75f;
        CruiseGoal += (CAR_STRAIGHT_RPM - CAR_CORNER_RPM) * Tracker->Pace * (1.0f - Severity);
        Ratio = ArcTurnRatio(Tracker, TravelMm, YawRad);
        float demand = Magnitude(Ratio) + .45f*Magnitude(Ratio-Tracker->LastRatio);
        Tracker->LastRatio = Ratio;
        Tracker->TurnLoad += (demand>Tracker->TurnLoad ? .44f : .061f)*(demand-Tracker->TurnLoad);
        float budget = CAR_STRAIGHT_RPM*Tracker->Pace /
                       (1+0.73f*Limit(Tracker->TurnLoad-.09f,0,1.7f));
        if (budget<CruiseGoal) CruiseGoal=budget;
    }
    else
    {
        Tracker->PointCount = 0u;
        Tracker->TravelSinceSampleMm = 0.0f;
    }
    if (!Visible && Tracker->Bridge)
    {
        float travelled=Tracker->GapTravel;
        CruiseGoal=fmaxf(CAR_CORNER_RPM*Tracker->Pace,
                         fminf(Tracker->CruiseRpm, 0.75f*CAR_STRAIGHT_RPM*Tracker->Pace));
        float yaw=2.0f*MeasuredTurn*WHEEL_MM_PER_TICK_PER_RPM/CAR_AXLE_TRACK_MM;
        Tracker->GapYaw+=yaw;
        float guess=Tracker->GapRatio;
        if (Tracker->Bridge==2u) {
            float decay=Limit(1-travelled/60.0f,0,1);
            guess*=(0.80f*decay);
            guess-=.55f*Tracker->GapYaw;
        } else {
            float steer=Tracker->LastPosition;
            if (Magnitude(steer)>.34f) guess+=steer*0.70f*Limit(travelled/38,0,1);
            else guess+=(0.18f*(steer<0?-1:1))*sinf(travelled*.065f);
        }
        Tracker->LastTurnRpm=Tracker->CruiseRpm*Limit(guess,-1,1);
    }
    Tracker->CruiseRpm += Limit(CruiseGoal - Tracker->CruiseRpm, -7.50f, 2.00f);
    Centre = Tracker->CruiseRpm;
    if (Visible) Tracker->LastTurnRpm = Centre * Ratio;
    Turn = Tracker->LastTurnRpm;
    Turn += Limit(0.20f * (Turn - MeasuredTurn), -14.0f, 14.0f);
    Turn = Limit(Turn, -Centre, Centre);
    *LeftTarget = Centre + Turn;
    *RightTarget = Centre - Turn;
    Outer = Centre + Magnitude(Turn);
    /* Preserve curvature at the wheel ceiling by scaling both requests together. */
    if (Outer > CAR_WHEEL_MAX_RPM)
    {
        float Inner = (Centre - Magnitude(Turn)) * (CAR_WHEEL_MAX_RPM / Outer);
        *LeftTarget = Turn > 0.0f ? CAR_WHEEL_MAX_RPM : Inner;
        *RightTarget = Turn > 0.0f ? Inner : CAR_WHEEL_MAX_RPM;
    }
}
