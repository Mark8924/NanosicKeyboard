#ifndef NANOSIC_TOUCH_SMOOTH_H
#define NANOSIC_TOUCH_SMOOTH_H
#include <stdint.h>
#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute push (__attribute__((target("nofp,nosimd"))), apply_to = function)
#endif
enum { NTS_X=3047,NTS_Y=2031,NTS_SCALE=8,NTS_Q=65536,
       NTS_XMAX=24376,NTS_YMAX=16248,NTS_N=3,NTS_BYTES=23,NTS_CAP=16 };
typedef struct { int32_t p,z[3]; } NtsAxis;
typedef struct {
    NtsAxis a[2];
    int32_t speed,dt;
    uint8_t id,conf,age;
} NtsTrack;
typedef struct { uint8_t b[23],edge; } NtsPacket;
typedef struct { uint64_t at; int32_t p[6]; } NtsKnot;
typedef struct {
    NtsTrack tr[3];
    NtsPacket fifo[16];
    NtsKnot h[6];
    int32_t v[2];
    int8_t dir[6];
    uint8_t model[23],sent[23],head,used,n,button,quarantine,nh,trust,timed,starved;
    uint64_t stamp,sample;
    uint32_t malformed,deferred,overflow,ties,lag,predict,flat,blend;
} NtsState;
static inline void nts_zero(void *p,unsigned n){
    while(n) ((uint8_t *)p)[--n]=0;
}
static inline void nts_init(NtsState *s){
    nts_zero(s,sizeof *s);
    s->lag=75; s->predict=1; s->blend=32768;
}
static inline uint16_t nts_le(const uint8_t *p){return p[0]+256u*p[1];}
static inline void nts_put(uint8_t *p,uint16_t x){p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static inline int nts_clock(int64_t q,int64_t f,uint64_t *t){
    if(q<0 || f<10000 || f>INT64_C(1000000000000)) return 0;
    *t=(uint64_t)(q/f)*10000+(uint64_t)(q%f)*10000/(uint64_t)f;
    return 1;
}
static inline int32_t nts_abs(int32_t x){return x<0?-x:x;}
static inline int32_t nts_mix(int32_t a,int32_t b,int32_t w){
    int64_t d=((int64_t)b-a)*w;
    return a+(int32_t)((d+(d<0?-32768:32768))/65536);
}
static inline const uint8_t *nts_front(const NtsState *s){
    return s->used?s->fifo[s->head].b:(const uint8_t *)0;
}
static inline void nts_ack(NtsState *s){
    if(!s->used) return;
    for(int i=0;i<23;i++) s->sent[i]=nts_front(s)[i];
    s->starved=0;
    s->head=(s->head+1)&15; --s->used;
}
static inline const uint8_t *nts_tail(const NtsState *s){
    return s->used?s->fifo[(s->head+s->used+15)&15].b:s->sent;
}
static inline void nts_drop(NtsState *s){
    if(s->used && !s->fifo[(s->head+s->used+15)&15].edge) --s->used;
}
static inline const uint8_t *nts_find(const uint8_t *b,uint8_t id){
    for(int i=0;i<b[21];i++){
        const uint8_t *p=b+1+6*i;
        if((p[0]&2)&&p[1]==id) return p;
    }
    return (const uint8_t *)0;
}
/* Requires a free slot. */
static inline void nts_store(NtsState *s,const uint8_t *b,int edge,uint64_t t){
    NtsPacket *p=&s->fifo[(s->head+s->used)&15];
    for(int i=0;i<23;i++) p->b[i]=b[i];
    if(s->timed && t<=s->stamp){++s->ties;t=s->stamp+(s->stamp!=UINT64_MAX);}
    nts_put(p->b+19,(uint16_t)t); s->stamp=t; s->timed=1;
    p->edge=(uint8_t)edge; ++s->used;
}
static inline void nts_seed(NtsTrack *r,const uint8_t *p){
    r->id=p[1]; r->conf=p[0]&1; r->age=0; r->speed=r->dt=0;
    for(int k=0;k<2;k++){
        NtsAxis *a=&r->a[k];
        int x=nts_le(p+2+2*k);
        a->p=x*8192;
        a->z[0]=a->z[1]=a->z[2]=(x+4)/8;
    }
}
static inline void nts_barrier(NtsState *s,uint64_t t,uint8_t keep){
    uint8_t b[23]={0x19};
    s->head=s->used=s->nh=s->n=s->trust=s->quarantine=s->starved=0;
    s->sample=t;
    for(int i=0;i<s->sent[21];i++){
        const uint8_t *p=s->sent+1+6*i;
        if(!(p[0]&2)) continue;
        uint8_t *q=b+1+6*b[21]++;
        for(int k=0;k<6;k++) q[k]=p[k];
        if(keep&1) nts_seed(&s->tr[s->n++],p); else q[0]&=1;
    }
    b[22]=s->button=(keep&2)?s->sent[22]:0;
    if(b[21]||s->sent[22]) nts_store(s,b,1,t);
}
static inline void nts_release(NtsState *s,uint64_t t){nts_barrier(s,t,0);}
static inline int nts_queue(NtsState *s,uint8_t *b,int edge,uint64_t t){
    nts_drop(s);
    if(s->used==16){
        if(!edge) return 0;
        int held=s->n||s->button;
        ++s->overflow; nts_release(s,t); s->quarantine=(uint8_t)held;
        return -1;
    }
    nts_store(s,b,edge,t); return 1;
}
/* b has stable ID order, live count s->n, releases first. */
static inline int nts_feed(NtsState *s,uint8_t b[23],int edge,uint64_t t){
    uint64_t dt=t>s->sample?t-s->sample:0;
    if(edge || !dt || dt>400 || !s->nh){
        nts_drop(s);
        s->nh=s->trust=0; s->v[0]=s->v[1]=0;
        nts_zero(s->dir,6);
    }
    if(edge) for(int i=0;i<b[21];i++){
        uint8_t *p=b+1+6*i;
        const uint8_t *q=nts_find(nts_tail(s),p[1]);
        if(q) for(int k=2;k<6;k++) p[k]=q[k];
    }
    s->sample=t;
    if(!s->n) return nts_queue(s,b,1,t);
    if(s->nh==6){
        for(int i=1;i<6;i++) s->h[i-1]=s->h[i];
        --s->nh;
    }
    NtsKnot *z=&s->h[s->nh++];
    z->at=t;
    nts_zero(s->model,23);
    s->model[0]=0x19;s->model[21]=s->n;s->model[22]=s->button;
    int n=0,conf=1;
    for(int i=0;i<b[21];i++){
        const uint8_t *p=b+1+6*i;
        if(!(p[0]&2)) continue;
        conf&=p[0]&1;
        s->model[1+6*n]=p[0];s->model[2+6*n]=p[1];
        z->p[2*n]=nts_le(p+2);z->p[2*n+1]=nts_le(p+4);
        n++;
    }
    int32_t w[2]={0,0};
    if(s->nh>=2) for(int i=0;i<2*n;i++){
        int d=z->p[i]-z[-1].p[i];
        if(d) s->dir[i]=d>0?1:-1;
        w[i&1]+=d;
    }
    s->trust=0;
    if(s->nh>=2 && dt>=50 && dt<=240 && conf && n){
        for(int k=0;k<2;k++) w[k]=(int32_t)((int64_t)w[k]*65536/(int)(dt*n));
        int d=nts_abs(w[0])+nts_abs(w[1]);
        int err=nts_abs(w[0]-s->v[0])+nts_abs(w[1]-s->v[1]);
        int good=d>=10000 && err<=d/2 && s->nh>=3;
        for(int i=0;i<2*n;i++){
            int dx=z->p[i]-z[-1].p[i];
            if(nts_abs((int)((int64_t)dx*65536/(int)dt)-w[i&1])>d/3) good=0;
        }
        for(int k=0;k<2;k++)
            s->v[k]=good && (int64_t)w[k]*s->v[k]>0?
                nts_mix(s->v[k],w[k],40960):w[k];
        s->trust=(uint8_t)good;
    } else s->v[0]=s->v[1]=0;
    return edge||s->nh==1?nts_queue(s,b,edge,t):0;
}
static inline int nts_curve(const NtsState *s,int j,int k,uint64_t t){
    const NtsKnot *a=s->h+j,*b=a+1;
    int dt=(int)(b->at-a->at),d=b->p[k]-a->p[k];
    int u=(int)((t-a->at)*65536/(unsigned)dt),m=d,end=d;
    if(j){
        m=(a->p[k]-a[-1].p[k])*dt/(int)(a->at-a[-1].at);
        if((int64_t)m*d<=0) m=0;
        else if(nts_abs(m)>2*nts_abs(d)) m=2*d;
    }
    if(s->flat) m=end=0;
    int64_t v=(int64_t)(m+end-2*d)*u;
    v=(v+(int64_t)(3*d-2*m-end)*65536)*u/65536;
    v=(v+(int64_t)m*65536)*u/65536;
    int q=(int)((v+(v<0?-32768:32768))/65536);
    if((int64_t)q*d<0) q=0;
    if(nts_abs(q)>nts_abs(d)) q=d;
    return a->p[k]+q;
}
static inline int nts_live(const NtsState *s,uint64_t t){
    return s->n && s->nh && !s->quarantine && (t<=s->sample||t-s->sample<320);
}
static inline int nts_tick(NtsState *s,uint64_t now){
    if(!nts_live(s,now)) return 0;
    uint64_t t=now>s->lag?now-s->lag:0;
    int j=0,lead[2]={0,0};
    while(j+1<s->nh && s->h[j+1].at<=t) j++;
    if(s->predict && s->trust && t>s->sample){
        int64_t age=(int64_t)(t-s->sample);
        int64_t speed=nts_abs(s->v[0])+nts_abs(s->v[1]);
        int64_t den=(age+120)*65536*48+age*120*speed;
        for(int k=0;k<2;k++) lead[k]=(int)((int64_t)s->v[k]*age*120*48/den);
    }
    uint8_t b[23];
    for(int i=0;i<23;i++) b[i]=s->model[i];
    int changed=0;
    for(int i=0;i<s->n;i++){
        uint8_t *p=b+1+6*i;
        const uint8_t *q=nts_find(nts_tail(s),p[1]);
        for(int axis=0;axis<2;axis++){
            int k=2*i+axis,x=s->h[j].p[k]+lead[axis];
            if(t>s->h[j].at && j+1<s->nh) x=nts_curve(s,j,k,t);
            int lim=axis?NTS_YMAX:NTS_XMAX;
            x=x<0?0:x>lim?lim:x;
            if(q){
                int prev=nts_le(q+2+2*axis);
                if(s->predict && s->nh>=2){
                    const NtsKnot *z=s->h+s->nh-1;
                    int dx=z->p[k]-z[-1].p[k],e=prev-z->p[k];
                    if((dx>0 && x<prev)||(dx<0 && x>prev)||
                       (!dx && e*s->dir[k]>0 && nts_abs(e)<=48)) x=prev;
                }
                if(s->blend && nts_abs(prev-x)>1 && now>=s->sample && now-s->sample<250)
                    x=nts_mix(x,prev,(int)s->blend);
                if(prev!=x) changed=1;
            } else changed=1;
            nts_put(p+2+2*axis,(uint16_t)x);
        }
    }
    return changed?nts_queue(s,b,0,now):0;
}
/* Before a lift under read starvation, keep one motion sample for a
 * delivered contact. Otherwise nts_feed drops the tail and rebases the
 * lift to the original down, turning a swipe into a stationary tap. */
static inline void nts_finish_motion(NtsState *s){
    if(!s->n || !s->nh || s->quarantine) return;
    if(s->nh>1 && !s->used) (void)nts_tick(s,s->sample+s->lag);
    if(s->used) s->fifo[(s->head+s->used-1)&15].edge=1;
}
static inline int nts_gain(int v){
    if(v<=2000) return 0;
    if(v>=20000) return 65536;
    int64_t u=(v-2000)*65536/18000;
    u=u*(131072-u)/65536;
    return (int)((u*u/65536)*(196608-2*u)/65536);
}
static inline int nts_norm(int x,int y){
    x=31*nts_abs(x); y=27*nts_abs(y);
    return x>y?x+3*y/8:y+3*x/8;
}
static inline int nts_push(NtsState *s,const uint8_t raw[21],uint8_t sel,uint64_t t){
    uint8_t b[23]={0x19},live[3][6]={{0}},used[3]={0};
    int m=0,bad=raw[0]!=0x19||raw[20]>3;
    int btn=(sel&2)?raw[1]&1:0;
    for(int i=0;i<3;i++){
        const uint8_t *p=raw+2+6*i;
        if(!(p[0]&1)) continue;
        for(int j=0;j<m;j++) if(live[j][1]==p[1]) bad=1;
        uint8_t *q=live[m++];
        q[0]=2|((p[0]>>2)&1);q[1]=p[1];
        for(int k=0;k<2;k++){
            int x=nts_le(p+2+2*k);
            if(x>(k?NTS_Y:NTS_X)) bad=1;
            nts_put(q+2+2*k,(uint16_t)(8*x));
        }
    }
    if(bad){
        ++s->malformed;
        if(!s->quarantine) nts_release(s,t);
        s->quarantine=1; return -1;
    }
    if(s->quarantine && (m||(raw[1]&3))) return -1;
    s->quarantine=0;
    if(!(sel&1)) m=0;
    if(!m && !s->n && btn==s->button) return 0;
    uint64_t gap=t>s->sample?t-s->sample:0;
    int dt=gap<40?40:gap>200?200:(int)gap;
    int n=0,up=0,idx[3],edge=btn!=s->button,shared=0,rate[3]={0};
    for(int i=0;i<s->n;i++){
        int j=0;
        while(j<m && live[j][1]!=s->tr[i].id) ++j;
        if(j==m){
            uint8_t *q=b+1+6*up++;
            q[0]=s->tr[i].conf;q[1]=s->tr[i].id;edge=1;continue;
        }
        used[j]=1;idx[n]=j;
        if(n!=i) s->tr[n]=s->tr[i];
        if(s->tr[n].conf!=(live[j][0]&1)) edge=1;
        ++n;
    }
    for(int j=0;j<m;j++) if(!used[j]){
        if(n+up==3){++s->deferred;continue;}
        idx[n++]=j;edge=1;
    }
    if(!edge && gap<=400) for(int i=0;i<n;i++){
        NtsTrack *r=&s->tr[i]; const uint8_t *p=live[idx[i]];
        int x=nts_le(p+2)/8,y=nts_le(p+4)/8;
        int d=nts_norm(x-r->a[0].z[0],y-r->a[1].z[0]);
        int span=nts_norm(x-r->a[0].z[1],y-r->a[1].z[1]);
        int period=dt+r->dt;
        r->dt=dt;
        r->speed=nts_mix(r->speed,(span*10000+period/2)/period,dt*65536/(dt+160));
        int v=d>80?(d-80)*10000/dt:0;
        rate[i]=v>r->speed?v:r->speed;
        if(r->conf && rate[i]>shared) shared=rate[i];
    }
    for(int i=0;i<n;i++){
        NtsTrack *r=&s->tr[i];const uint8_t *p=live[idx[i]];
        uint8_t *q=b+1+6*(up+i);
        if(edge || gap>400) nts_seed(r,p);
        else {
            int g=nts_gain(r->conf?shared:rate[i]);
            int hold=!r->age && nts_abs(nts_le(p+2)/8-r->a[0].z[0])<=1 &&
                                 nts_abs(nts_le(p+4)/8-r->a[1].z[0])<=1;
            for(int k=0;k<2;k++){
                NtsAxis *a=&r->a[k];int x=nts_le(p+2+2*k)/8,z=x*65536;
                int box=(x+a->z[0]+a->z[1]+a->z[2])*16384;
                int goal=nts_mix(box,z,g);
                if(z>=a->p) goal=goal<a->p?a->p:goal>z?z:goal;
                else goal=goal>a->p?a->p:goal<z?z:goal;
                if(!hold) a->p=nts_mix(a->p,goal,nts_mix(dt*65536/(dt+100),65536,g));
                a->z[2]=a->z[1];a->z[1]=a->z[0];a->z[0]=x;
            }
            r->age=1;
        }
        q[0]=p[0];q[1]=p[1];
        for(int k=0;k<2;k++) nts_put(q+2+2*k,(uint16_t)((r->a[k].p+4096)/8192));
    }
    s->n=(uint8_t)n;b[21]=(uint8_t)(n+up);b[22]=s->button=(uint8_t)btn;
    return nts_feed(s,b,edge,t);
}
#if defined(__clang__) && defined(__aarch64__) && defined(_MSC_VER)
#pragma clang attribute pop
#endif
#endif
