/*------------------------------------------------------------------------------
* t_ubx.c : u-blox UBX decoder and rtk server input buffer test
*
*   Regression tests for
*    - RXM-RAWX / RXM-SFRBX decoding (incl. SBAS preamble filtering)
*    - rtksvr input buffer handling: decoderaw() must consume the bytes it
*      decoded, otherwise the buffer fills up and the same bytes are decoded
*      in every server cycle (see TODO_UBXchc.md)
*-----------------------------------------------------------------------------*/
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include "../../src/rtklib.h"

static int nfail=0;

static void check(int cond, const char *msg)
{
    printf("%s: %s\n",cond?"PASS":"FAIL",msg);
    if (!cond) nfail++;
}
/* append a ubx frame (with checksum) to buff, return new length --------------*/
static int add_ubx(uint8_t *buff, int n, uint8_t cls, uint8_t id,
                   const uint8_t *payload, int len)
{
    uint8_t cka=0,ckb=0;
    int i,start=n;
    
    buff[n++]=0xB5; buff[n++]=0x62;
    buff[n++]=cls;  buff[n++]=id;
    buff[n++]=len&0xFF; buff[n++]=(len>>8)&0xFF;
    for (i=0;i<len;i++) buff[n++]=payload[i];
    for (i=start+2;i<n;i++) {
        cka+=buff[i]; ckb+=cka;
    }
    buff[n++]=cka; buff[n++]=ckb;
    return n;
}
/* append a RXM-RAWX with two measurements (GPS 5, GAL 11) --------------------*/
static int add_rawx(uint8_t *buff, int n, double tow, int week)
{
    uint8_t p[16+32*2];
    double pr=2.2e7,cp=1.1e8;
    float dop=1000.0f;
    uint16_t wk=(uint16_t)week;
    int i;
    
    memset(p,0,sizeof(p));
    memcpy(p   ,&tow,8);   /* rcvTow (s) */
    memcpy(p+ 8,&wk ,2);   /* week */
    p[10]=18;              /* leapS */
    p[11]=2;               /* numMeas */
    p[12]=1;               /* recStat */
    p[13]=1;               /* version */
    for (i=0;i<2;i++) {
        uint8_t *q=p+16+32*i;
        memcpy(q   ,&pr ,8);   /* prMes (m) */
        memcpy(q+ 8,&cp ,8);   /* cpMes (cyc) */
        memcpy(q+16,&dop,4);   /* doMes (Hz) */
        q[20]=i==0?0:2;        /* gnssId: GPS/GAL */
        q[21]=i==0?5:11;       /* svId */
        q[22]=0;               /* sigId: L1C/A, E1C */
        q[23]=7;               /* freqId */
        q[24]=0x30; q[25]=0;   /* locktime (ms) */
        q[26]=45;              /* cn0 (dBHz) */
        q[27]=0x0c;            /* prStdev */
        q[28]=0x00;            /* cpStdev */
        q[30]=0x07;            /* trkStat: pr/cp valid */
    }
    return add_ubx(buff,n,0x02,0x15,p,sizeof(p));
}
/* append a RXM-SFRBX (SBAS, 8 words), preamble byte selects valid frame ------ */
static int add_sfrbx_sbas(uint8_t *buff, int n, uint8_t preamble)
{
    uint8_t p[8+4*8];
    
    memset(p,0,sizeof(p));
    p[0]=1;  /* gnssId: SBAS */
    p[1]=136;/* svId */
    p[2]=0;  /* sigId */
    p[4]=8;  /* numWords */
    p[6]=2;  /* version */
    /* first word: U4() is little endian, so the preamble is the last byte */
    p[8+3]=preamble;
    return add_ubx(buff,n,0x02,0x13,p,sizeof(p));
}
/* decoder test ---------------------------------------------------------------*/
static void test_decoder(void)
{
    static uint8_t buff[8192];
    raw_t raw;
    int i,n=0,ret,epochs=0,sbas=0,err=0;
    
    n=add_rawx(buff,n,345600.0,2200);
    n=add_sfrbx_sbas(buff,n,0x53);   /* valid SBAS L1 preamble */
    n=add_sfrbx_sbas(buff,n,0x00);   /* no valid frame data */
    n=add_rawx(buff,n,345601.0,2200);
    n=add_sfrbx_sbas(buff,n,0x9a);   /* wrong preamble */
    
    /* corrupt checksum of the last frame */
    buff[n-1]^=0xFF;
    
    init_raw(&raw,STRFMT_UBX);
    for (i=0;i<n;i++) {
        ret=input_raw(&raw,STRFMT_UBX,buff[i]);
        if      (ret==1) epochs++;
        else if (ret==3) sbas++;
        else if (ret<0)  err++;
    }
    printf("       decoded messages: obs=%d sbas=%d err=%d\n",epochs,sbas,err);
    check(epochs==2,"decoder: 2 RXM-RAWX epochs decoded");
    check(raw.obs.n==2,"decoder: 2 observations per epoch");
    check(sbas==1,"decoder: only the frame with SBAS preamble 0x53 accepted");
    check(err==1,"decoder: bad checksum counted as error");
    
    free_raw(&raw);
}
/* rtk server input buffer test -----------------------------------------------*/
static void test_svr_buffer(void)
{
    static uint8_t buff[65536];
    char path[]="/tmp/t_ubx_XXXXXX";
    const char *paths[8]={"","","","","","","",""};
    const char *cmds[3]={NULL,NULL,NULL};
    const char *cmds_p[3]={NULL,NULL,NULL};
    const char *rcvopts[3]={"","",""};
    double nmeapos[3]={0.0,0.0,0.0};
    prcopt_t prcopt=prcopt_default;
    solopt_t solopt[2]={solopt_default,solopt_default};
    int strs[8]={STR_NONE,STR_NONE,STR_NONE,STR_NONE,STR_NONE,STR_NONE,STR_NONE,
                 STR_NONE};
    int formats[3]={STRFMT_UBX,STRFMT_UBX,STRFMT_UBX};
    rtksvr_t svr;
    char errmsg[1024]="";
    int i,n=0,fd,nb=0,nobs=0;
    const int nech=20;
    
    for (i=0;i<nech;i++) n=add_rawx(buff,n,345600.0+i,2200);
    
    if ((fd=mkstemp(path))<0) {
        check(0,"server: temp file");
        return;
    }
    if (write(fd,buff,n)!=(ssize_t)n) {
        close(fd); unlink(path);
        check(0,"server: write temp file");
        return;
    }
    close(fd);
    
    memset(&svr,0,sizeof(svr));
    if (!rtksvrinit(&svr)) {
        unlink(path);
        check(0,"server: rtksvrinit");
        return;
    }
    paths[0]=path;
    strs[0]=STR_FILE;
    
    if (!rtksvrstart(&svr,10,32768,strs,paths,formats,0,cmds,cmds_p,rcvopts,
                     0,0,nmeapos,&prcopt,solopt,NULL,errmsg)) {
        printf("       start error: %s\n",errmsg);
        rtksvrfree(&svr);
        unlink(path);
        check(0,"server: rtksvrstart");
        return;
    }
    /* let the server thread read and decode the whole file */
    for (i=0;i<50;i++) {
        sleepms(20);
        rtksvrlock(&svr);
        nb=svr.nb[0]; nobs=(int)svr.nmsg[0][0];
        rtksvrunlock(&svr);
        if (nobs>=nech) break;
    }
    rtksvrstop(&svr,cmds);
    rtksvrfree(&svr);
    unlink(path);
    
    check(nobs==nech,"server: message counter equals number of epochs");
    check(nb==0,"server: input buffer drained (was left full before the fix)");
}
int main(void)
{
    test_decoder();
    test_svr_buffer();
    
    if (nfail) {
        fprintf(stderr,"%d test(s) FAILED\n",nfail);
        return 1;
    }
    printf("all ubx tests passed\n");
    return 0;
}
