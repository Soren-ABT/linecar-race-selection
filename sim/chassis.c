#include "chassis.h"
#include <math.h>

void Chassis_Init(const ChassisParams *p, ChassisState *s, double axleX, double axleY, double heading)
{
    double c = cos(heading), t = sin(heading);
    *s = (ChassisState){0};
    s->heading = heading;
    s->casterHeading = heading+p->initialCasterAngle;
    s->x = axleX + c * p->cgX - t * p->cgY;
    s->y = axleY + t * p->cgX + c * p->cgY;
}

void Chassis_Axle(const ChassisParams *p, const ChassisState *s, double *x, double *y)
{
    double c = cos(s->heading), t = sin(s->heading);
    *x = s->x - c * p->cgX + t * p->cgY;
    *y = s->y - t * p->cgX - c * p->cgY;
}

/* Vertical force and pitch/roll moment balance on level ground. The projection
 * of the effective load shifts opposite the planar acceleration by h*a/g. */
static int contactLoads(const ChassisParams *p,double axBody,double ayBody,double casterX,
                        double casterY,double normal[3])
{
    if (fabs(casterX)<1e-8 || p->track<=0) {
        normal[0]=normal[1]=normal[2]=0;
        return 0;
    }
    double weight = p->mass * CHASSIS_G;
    double lateralMoment = p->mass * (CHASSIS_G * p->cgY - p->cgHeight * ayBody);
    normal[2] = p->mass * (CHASSIS_G * p->cgX - p->cgHeight * axBody) / casterX;
    normal[1] = 0.5 * (weight - normal[2]) + (lateralMoment-casterY*normal[2]) / p->track;
    normal[0] = weight - normal[2] - normal[1];
    return normal[0] > 0.0 && normal[1] > 0.0 && normal[2] > 0.0;
}

int Chassis_Loads(const ChassisParams *p,double axBody,double ayBody,double normal[3])
{
    return contactLoads(p,axBody,ayBody,p->casterX,p->casterY,normal);
}

/* casterX is the contact position when the fork points straight ahead. */
void Chassis_CasterContact(const ChassisParams *p,const ChassisState *s,double *x,double *y)
{
    *x=p->casterX; *y=p->casterY;
    if (p->casterTrail>0)
    {
        double phi=s->casterHeading-s->heading;
        *x+=p->casterTrail*(1-cos(phi)); *y-=p->casterTrail*sin(phi);
    }
}

int Chassis_ContactLoads(const ChassisParams *p,const ChassisState *s,double normal[3])
{
    double x,y;
    Chassis_CasterContact(p,s,&x,&y);
    return contactLoads(p,s->axBody,s->ayBody,x,y,normal);
}

/* Output-shaft DC torque/speed line. A low-duty dead band and weak zero-duty
 * coasting drag are assumptions for this unknown gearbox and bridge. */
static double MotorFreeStep(const ChassisParams *p, int i, double omega, uint16_t duty,
                            double voltageScale, double normal, double radius,double dt)
{
    double throttle = fmax(0.0, ((double)duty - 32.0) / 968.0);
    double drag = p->stallTorque / p->freeOmega[i];
    if (throttle == 0.0) drag *= 0.08;
    double dtOverI = dt / p->wheelInertia;
    double freeOmega = (omega + dtOverI * p->stallTorque * voltageScale * throttle) /
                       (1.0 + dtOverI * drag);
    double rollingLoss = dtOverI * p->driveRolling * normal * radius;
    return copysign(fmax(0.0, fabs(freeOmega) - rollingLoss), freeOmega);
}

/* Low-speed compliant tire. Solve the two slip-force equations implicitly
 * for this contact, including its coupling through yaw and wheel inertia.
 * Both tire forces are then restricted to a single Coulomb friction circle. */
static int DriveForce(const ChassisParams *p, double x, double y, double slipX, double slipY,
                      double normal, double mu, double radius,double dt, double *fx, double *fy)
{
    double xx = 0.050 / normal + dt * (1.0 / p->mass + y*y / p->yawInertia +
                                       radius*radius / p->wheelInertia);
    double yy = 0.045 / normal + dt * (1.0 / p->mass + x*x / p->yawInertia);
    double xy = -dt * x*y / p->yawInertia;
    double det = xx*yy - xy*xy;
    *fx = (yy * slipX - xy * slipY) / det;
    *fy = (xx * slipY - xy * slipX) / det;
    double magnitude2 = (*fx)*(*fx) + (*fy)*(*fy), limit = mu * normal;
    if (magnitude2 <= limit * limit) return 0;
    double scale = limit / sqrt(magnitude2);
    *fx *= scale;
    *fy *= scale;
    return 1;
}

/* The trailing contact pulls the fork into the direction of travel. Resolve
 * lateral slip and fork rotation implicitly. Transfer the force and bearing
 * reaction at the pivot to the chassis, keeping the fork's inertia separate. */
static unsigned swivelForce(const ChassisParams *p,ChassisState *s,double u,double v,double normal,
                           double mu,double dt,double *fx,double *fy,double *yawMoment)
{
    double phi=s->casterHeading-s->heading, c=cos(phi), t=sin(phi);
    double px=p->casterX+p->casterTrail-p->cgX, py=p->casterY-p->cgY;
    double vx=u-s->yawRate*py, vy=v+s->yawRate*px;
    double forward=vx*c+vy*t, side=-vx*t+vy*c;
    double inertia=p->swivelInertia+dt*p->swivelDamping;
    double freeRate=(p->swivelInertia*s->casterRate+dt*p->swivelDamping*s->yawRate)/inertia;
    double lever=px*c+py*t;
    double compliance=.095/normal+dt*(1.0/p->mass+lever*lever/p->yawInertia+
                                     p->casterTrail*p->casterTrail/inertia);
    double lateral=-(side-p->casterTrail*freeRate)/compliance;
    double rolling=-normal*p->casterRolling*forward/fmax(.015,fabs(forward));
    double cap=normal*mu, magnitude=hypot(lateral,rolling);
    unsigned limited=magnitude>cap;
    if (limited) { lateral*=cap/magnitude; rolling*=cap/magnitude; }
    double nextRate=freeRate-dt*p->casterTrail*lateral/inertia;
    s->casterHeading+=dt*.5*(s->casterRate+nextRate);
    s->casterRate=nextRate;
    *fx=c*rolling-t*lateral; *fy=t*rolling+c*lateral;
    *yawMoment=px*(*fy)-py*(*fx)+p->swivelDamping*(nextRate-s->yawRate);
    return limited;
}

int Chassis_Step(const ChassisParams *p, ChassisState *s, const uint16_t duty[2],
                 const double roadFactor[3], double voltageScale, double dt, ChassisContact *contact)
{
    contact->gripLimited = 0;
    double casterX,casterY;
    Chassis_CasterContact(p,s,&casterX,&casterY);
    if (!contactLoads(p,s->axBody,s->ayBody,casterX,casterY,contact->normal)) return 0;
    double c = cos(s->heading), t = sin(s->heading);
    double u = c*s->vx + t*s->vy, v = -t*s->vx + c*s->vy;
    double sumFx = 0.0, sumFy = 0.0, moment = 0.0;
    for (int i = 0; i < 2; ++i)
    {
        double x = -p->cgX, y = (i == 0 ? -0.5 : 0.5) * p->track - p->cgY;
        double omega0 = s->omega[i];
        double radius=p->radius*(i==0 ? 1+p->radiusMismatch : 1-p->radiusMismatch);
        double freeOmega = MotorFreeStep(p,i,omega0,duty[i],voltageScale,contact->normal[i],radius,dt);
        double slipX = radius * freeOmega - (u - s->yawRate*y);
        double slipY = -(v + s->yawRate*x);
        double fx, fy;
        if (DriveForce(p,x,y,slipX,slipY,contact->normal[i],p->grip*roadFactor[i],radius,dt,&fx,&fy))
            contact->gripLimited |= 1u << i;
        contact->fx[i] = fx;
        contact->fy[i] = fy;
        s->omega[i] = freeOmega - dt * radius * fx / p->wheelInertia;
        s->wheelAngle[i] += 0.5 * dt * (omega0 + s->omega[i]);
        sumFx += fx;
        sumFy += fy;
        moment += x*fy - y*fx;
    }

    /* An ideal freely aligning support wheel has rolling drag in its local
     * direction of travel. Regularize the direction below 0.015 m/s. */
    double casterFx,casterFy,casterMoment;
    if (p->casterTrail>0)
    {
        if (swivelForce(p,s,u,v,contact->normal[2],p->grip*roadFactor[2],dt,&casterFx,&casterFy,&casterMoment))
            contact->gripLimited |= 1u<<2;
    }
    else
    {
        casterX-=p->cgX; casterY-=p->cgY;
        double casterVx = u - s->yawRate*casterY, casterVy = v + s->yawRate*casterX;
        double casterSpeed = sqrt(casterVx*casterVx + casterVy*casterVy);
        double drag = contact->normal[2] * fmin(p->casterRolling, p->grip * roadFactor[2]) / fmax(casterSpeed, 0.015);
        casterFx=-drag*casterVx; casterFy=-drag*casterVy;
        casterMoment=casterX*casterFy-casterY*casterFx;
    }
    contact->fx[2]=casterFx; contact->fy[2]=casterFy;
    sumFx += casterFx;
    sumFy += casterFy;
    moment += casterMoment;

    s->axBody = sumFx / p->mass;
    s->ayBody = sumFy / p->mass;
    double dvx = (c*s->axBody - t*s->ayBody)*dt;
    double dvy = (t*s->axBody + c*s->ayBody)*dt;
    double dw = moment / p->yawInertia * dt;
    s->x += (s->vx + 0.5*dvx) * dt;
    s->y += (s->vy + 0.5*dvy) * dt;
    s->heading += (s->yawRate + 0.5*dw) * dt;
    s->vx += dvx;
    s->vy += dvy;
    s->yawRate += dw;
    return 1;
}
