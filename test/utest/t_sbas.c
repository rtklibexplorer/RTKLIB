/*------------------------------------------------------------------------------
* rtklib unit test driver : sbas prn mask change
*-----------------------------------------------------------------------------*/
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../../src/rtklib.h"

#define WEEK 2306

static void check(int ok, const char *what)
{
    if (ok) return;
    fprintf(stderr,"FAILED: %s\n",what);
    exit(1);
}
static int near(double a, double b) {return fabs(a-b)<1E-6;}

static sbsmsg_t header(int tow, int type)
{
    sbsmsg_t msg={0};
    msg.week=WEEK; msg.tow=tow; msg.prn=131;
    setbitu(msg.msg,0,8,0x53);
    setbitu(msg.msg,8,6,type);
    return msg;
}
/* type 1: mask with n gps satellites */
static void mask(nav_t *nav, int tow, int iodp, const int *prn, int n)
{
    sbsmsg_t msg=header(tow,1);
    int i;
    for (i=0;i<n;i++) setbitu(msg.msg,13+prn[i],1,1);
    setbitu(msg.msg,224,2,iodp);
    check(sbsupdatecorr(&msg,nav)==1,"type 1");
}
/* type 2: fast corrections of the first n slots */
static void fast(nav_t *nav, int tow, int iodp, const double *prc, int n)
{
    sbsmsg_t msg=header(tow,2);
    int i;
    setbitu(msg.msg,16,2,iodp);
    for (i=0;i<n;i++) {
        setbits(msg.msg,18+i*12,12,(int)(prc[i]/0.125));
        setbitu(msg.msg,174+i*4,4,2);
    }
    check(sbsupdatecorr(&msg,nav)==2,"type 2");
}
/* type 7: degradation factor 1 for all slots, which enables rrc */
static void degradation(nav_t *nav, int tow, int iodp)
{
    sbsmsg_t msg=header(tow,7);
    int i;
    setbitu(msg.msg,18,2,iodp);
    for (i=0;i<51;i++) setbitu(msg.msg,22+i*4,4,1);
    check(sbsupdatecorr(&msg,nav)==7,"type 7");
}
/* type 25: long term corrections of two slots, x only, in both halves */
static void longterm(nav_t *nav, int tow, int iodp, const int *iode,
                     const double *dx)
{
    sbsmsg_t msg=header(tow,25);
    int i,p;
    for (p=14;p<=120;p+=106) {
        for (i=0;i<2;i++) {
            setbitu(msg.msg,p+1+i*51,6,i+1);
            setbitu(msg.msg,p+7+i*51,8,iode[i]);
            setbits(msg.msg,p+15+i*51,9,(int)(dx[i]/0.125));
        }
        setbitu(msg.msg,p+103,2,iodp);
    }
    check(sbsupdatecorr(&msg,nav)==25,"type 25");
}
/* corrections of a satellite */
static int corr(const nav_t *nav, int tow, int prn, double *dx, double *dclk)
{
    double rs[6]={0},dts[2]={0},var;
    int ok=sbssatcorr(gpst2time(WEEK,tow),satno(SYS_GPS,prn),nav,rs,dts,&var);
    *dx=rs[0]; *dclk=dts[0]*CLIGHT;
    return ok;
}
int main(void)
{
    static nav_t nav;
    const int prn1[]={1,2},prn2[]={2,3},iode[]={42,77};
    const double prc1[]={10.0,-2.0},prc2[]={-2.0,1.0},dx1[]={5.0,1.0};
    const sbssatp_t *sat=nav.sbssat.sat;
    double dx,dclk;
    
    mask(&nav,1000,0,prn1,2);
    fast(&nav,1000,0,prc1,2);
    longterm(&nav,1000,0,iode,dx1);
    degradation(&nav,1000,0);
    check(corr(&nav,1000,1,&dx,&dclk)&&near(dx,5.0)&&near(dclk,10.0),"G01");
    check(corr(&nav,1000,2,&dx,&dclk)&&near(dx,1.0)&&near(dclk,-2.0),"G02");
    
    /* the same mask again keeps the corrections */
    mask(&nav,1001,0,prn1,2);
    check(corr(&nav,1001,1,&dx,&dclk)&&near(dx,5.0)&&near(dclk,10.0),
          "G01 with a repeated mask");
    
    /* G01 leaves, G02 moves to its slot and G03 takes the slot of G02 */
    mask(&nav,1002,1,prn2,2);
    check(corr(&nav,1002,2,&dx,&dclk)&&near(dx,1.0)&&near(dclk,-2.0),
          "G02 keeps its corrections in another slot");
    check(sat[0].lcorr.iode==77,"G02 keeps its iode in another slot");
    check(sat[1].fcorr.t0.time==0&&sat[1].lcorr.t0.time==0,
          "G03 starts without corrections");
    
    fast(&nav,1006,1,prc2,2);
    check(near(sat[0].fcorr.rrc,0.0),"G02 rrc from its own corrections");
    check(near(sat[1].fcorr.rrc,0.0),"G03 rrc starts from 0");
    
    /* a dropped satellite leaves nothing behind */
    mask(&nav,1008,2,prn2,1);
    mask(&nav,1009,3,prn2,2);
    check(sat[1].fcorr.t0.time==0,"G03 returns without corrections");
    
    printf("%s : OK\n",__FILE__);
    return 0;
}
