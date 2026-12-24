/*------------------------------------------------------------------------------
* rtklib unit test driver : single point positioning functions
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include "../../src/rtklib.h"

#define NOBS 8

/* pseudoranges of one system for a receiver clock bias, then pntpos() */
static void testsys(int sys, double dtr)
{
    static eph_t eph[NOBS];
    static geph_t geph[NOBS];
    static nav_t nav;
    obsd_t obs[NOBS]={{{0}}};
    prcopt_t opt=prcopt_default;
    sol_t sol={{0}};
    gtime_t time,trcv,ttx;
    double ep[]={2024,1,10,0,15,0},pos[]={35*D2R,-80*D2R,100.0},rr[3];
    double rs[6],dts[2],var,e[3],u[3],r,rate=OMGE,az,el,p,tt;
    char msg[128]="";
    int i,j,k,sat,stat,week;

    time=epoch2time(ep);      /* true receive time (GPST) */
    trcv=timeadd(time,dtr);   /* time by receiver clock */
    pos2ecef(pos,rr);

    memset(eph,0,sizeof(eph)); memset(geph,0,sizeof(geph));
    memset(&nav,0,sizeof(nav));
    nav.eph=eph; nav.geph=geph;

    for (i=0;i<NOBS;i++) {
        sat=satno(sys,i+1);
        az=i*2.0*PI/NOBS; el=(i%2?25.0:60.0)*D2R;

        /* satellite position in the direction of az/el */
        double enu[3]={sin(az)*cos(el),cos(az)*cos(el),sin(el)};
        enu2ecef(pos,enu,u);
        p=dot3(rr,u);
        r=-p+sqrt(p*p-dot3(rr,rr)+25.5E6*25.5E6);
        for (j=0;j<3;j++) rs[j]=rr[j]+r*u[j];

        if (sys==SYS_GLO) {
            geph[i].sat=sat; geph[i].toe=geph[i].tof=time;
            geph[i].taun=-1E-5*(i+1);
            for (j=0;j<3;j++) geph[i].pos[j]=rs[j];
            geph[i].vel[2]=3000.0;
            nav.ng++;
        }
        else {
            /* circular orbit through the position */
            eph[i].sat=sat; eph[i].toe=eph[i].toc=eph[i].ttr=timeadd(time,-60.0);
            eph[i].toes=time2gpst(eph[i].toe,&week); eph[i].week=week;
            eph[i].code=sys==SYS_GAL?(1<<9):0;
            eph[i].A=25.5E6; eph[i].i0=70.0*D2R;
            eph[i].M0=asin(rs[2]/25.5E6/sin(eph[i].i0));
            eph[i].OMG0=atan2(rs[1],rs[0])-atan2(sin(eph[i].M0)*cos(eph[i].i0),
                                                 cos(eph[i].M0))+rate*eph[i].toes;
            eph[i].f0=1E-5*(i+1);
            nav.n++;
        }
        /* pseudorange by light time iteration */
        for (k=0,tt=0.08;k<10;k++) {
            ttx=timeadd(time,-tt);
            if (sys==SYS_GLO) geph2pos(ttx,geph+i,rs,dts,&var);
            else              eph2pos (ttx,eph +i,rs,dts,&var);
            tt=geodist(rs,rr,e)/CLIGHT;
        }
        obs[i].time=trcv; obs[i].sat=sat; obs[i].rcv=1;
        obs[i].code[0]=CODE_L1C; obs[i].SNR[0]=45.0;
        obs[i].P[0]=CLIGHT*(tt+dtr-dts[0]);
    }
    opt.mode=PMODE_SINGLE; opt.navsys=sys;
    opt.ionoopt=IONOOPT_OFF; opt.tropopt=TROPOPT_OFF;

    stat=pntpos(obs,NOBS,&nav,&opt,&sol,NULL,NULL,msg);

    for (j=0;j<3;j++) e[j]=sol.rr[j]-rr[j];
    printf("sys=%2d dtr=%9.6f stat=%d pos err=%7.4f time err=%12.9f %s\n",sys,dtr,
           stat,norm(e,3),timediff(sol.time,time),msg);
    assert(stat);
    assert(norm(e,3)<0.1);
    assert(fabs(timediff(sol.time,time))<1E-8);
}
/* pntpos(): solution time is corrected by the receiver clock bias */
void utest1(void)
{
    double dtr[]={0.0,5E-4,-5E-4};
    int i;

    for (i=0;i<3;i++) {
        testsys(SYS_GPS,dtr[i]);
#ifdef ENAGLO
        testsys(SYS_GLO,dtr[i]);
#endif
#ifdef ENAGAL
        testsys(SYS_GAL,dtr[i]);
#endif
    }
    printf("%s utest1 : OK\n",__FILE__);
}
int main(void)
{
    utest1();
    return 0;
}
