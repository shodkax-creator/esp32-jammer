// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace sv {
constexpr int Samples=80, Bytes=50;
constexpr int MinMHz=1842, MaxMHz=2780;
// Width is the nominal channel width. The IQ rate is specified independently.
struct Channel {
    int low=2430, width=20;
    bool valid() const {
        return (width==10 || width==20 || width==40)
            && low>=MinMHz && low<=MaxMHz-width;
    }
    int center() const { return low+width/2; }
    int rate() const { return width==40 ? 80 : 40; }
    int sps() const { return width==10 ? 4 : 2; }
    // 20 and 40 use identical normalized pulse shapes. Keep their sync distinct.
    uint32_t sync() const {
        return width==10 ? 0xD391B74Cu : width==20 ? 0x6B1C4E97u : 0x2DA9C3B1u;
    }
};
struct Frame { uint8_t b[Bytes]; };
inline uint16_t crc(const uint8_t* b){
    uint16_t c=0xffff;
    for(int i=4;i<Bytes-2;i++){
        c^=uint16_t(b[i])<<8;
        for(int j=0;j<8;j++) c=uint16_t((c<<1)^((c&0x8000)?0x1021:0));
    }
    return c;
}
inline int clip(int x,int a,int b){return x<a?a:x>b?b:x;}
// IMA ADPCM. Each 10 ms frame carries its own initial state.
struct Codec {
    int pred=0,index=0;
    static constexpr int steps[89]={
        7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,
        50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,
        230,253,279,307,337,371,408,449,494,544,598,658,724,796,
        876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,
        2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,
        7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,
        20350,22385,24623,27086,29794,32767};
    int advance(int n){
        static const int adjust[]={-1,-1,-1,-1,2,4,6,8};
        int s=steps[index],d=(s>>3)+((n&4)?s:0)+((n&2)?s>>1:0)+((n&1)?s>>2:0);
        pred=clip(pred+((n&8)?-d:d),-32768,32767);
        index=clip(index+adjust[n&7],0,88);
        return pred;
    }
    void encode(Frame& f,uint8_t seq,const int16_t* pcm,Channel ch){
        auto b=f.b;
        for(int i=0;i<4;i++) b[i]=ch.sync()>>(24-8*i);
        b[4]=seq;b[5]=index;b[6]=uint16_t(pred)>>8;b[7]=uint8_t(pred);
        for(int i=0;i<Samples;i++){
            int d=(int(pcm[2*i])+pcm[2*i+1])/2-pred;
            int n=(d<0?8:0)|clip((d<0?-d:d)*4/steps[index],0,7);
            advance(n);
            if(i&1)b[8+i/2]|=n;else b[8+i/2]=n<<4;
        }
        uint16_t c=crc(b); b[48]=c>>8;b[49]=uint8_t(c);
    }
    static void decode(const Frame& f,int16_t* pcm){
        auto b=f.b;
        Codec s{int16_t((b[6]<<8)|b[7]),b[5]};
        for(int i=0;i<Samples;i++)pcm[i]=s.advance((b[8+i/2]>>((i&1)?0:4))&15);
    }
};

// Differential pi/2 BPSK. The 32 sync bits each span four transitions so RX
// can look for sync at half the chip rate. Payload uses (+,+,-) per bit.
// Every chip carries payload data, coding redundancy or framing.
constexpr int Lead=12, Header=4*32, Payload=(Bytes-4)*8, Chips=1280;
constexpr int Active=Header+3*Payload;
constexpr int WordsMax=Chips*4;
constexpr int BankWords=3*WordsMax;
static_assert(Lead+Active+6<Chips && BankWords<=16380);
inline int words(Channel ch){return Chips*ch.sps();}

// Break up long runs in ADPCM. This fixed mask provides no confidentiality.
inline uint8_t mask(int j){
    uint32_t v=uint32_t(j)*0x9e3779b9u;
    return uint8_t((v^(v>>13))>>8);
}
inline uint32_t pack(int i,int q){
    return (uint32_t(i)&1023u)|((uint32_t(q)&1023u)<<10);
}
// Raised cosine, roll-off 0.32, six chips on either side. The two axes
// alternate, so only six nonzero symbols contribute to each axis.
inline int pulse(const int8_t* s,int phase,int parity){
    static constexpr int h[]={
        300,268,186,85,0,-46,-51,-28,0,18,20,11,0,-6,-6,-3,0,1,1,0,0,1,1,1,0
    };
    int sum=0;
    for(int k=-4-parity;k<=6;k+=2){
        int t=4*k-phase;
        sum+=s[k]*h[t<0?-t:t];
    }
    return sum;
}
inline void modulate(const Frame& f,uint32_t* dst,Channel ch){
    int8_t train[Chips+12]={};
    int8_t* s=train+6;
    int pos=Lead;
    s[pos]=1;
    auto rotate=[&](int direction){
        s[pos+1]=s[pos]*((pos&1)?-direction:direction);
        ++pos;
    };
    for(int j=0;j<Bytes;j++){
        unsigned data=f.b[j]^(j<4?0:mask(j));
        for(int b=7;b>=0;--b){
            int d=(data>>b)&1 ? 1 : -1;
            rotate(d);rotate(d);
            if(j<4){rotate(d);rotate(d);}
            else rotate(-d);
        }
    }
    for(int n=0;n<Chips;n++){
        const int8_t* p=s+n;
        *dst++=n&1 ? pack(0,300*p[0]) : pack(300*p[0],0);
        auto interp=[&](int phase){
            return pack(pulse(p,phase,n&1),pulse(p,phase,1-(n&1)));
        };
        if(ch.sps()==4)*dst++=interp(1);
        *dst++=interp(2);
        if(ch.sps()==4)*dst++=interp(3);
    }
}

// NoModem RX words have the opposite field order to the DAC.
inline int sx(uint32_t x){return int((x&1023)^512)-512;}
inline int product(uint32_t a,uint32_t b){
    return sx(a>>10)*sx(b)-sx(a)*sx(b>>10);
}
template<int S> inline int metric(const uint32_t* p){
    return product(p[0],p[S])+product(p[S],p[2*S])-product(p[2*S],p[3*S]);
}
template<int S> inline bool unpack(const uint32_t* p,bool inv,Frame& f){
    for(int j=4;j<Bytes;j++){
        unsigned v=0;
        for(int k=0;k<8;k++,p+=3*S)v=(v<<1)|((metric<S>(p)>0)^inv);
        f.b[j]=uint8_t(v)^mask(j);
    }
    return f.b[5]<=88 && crc(f.b)==((f.b[48]<<8)|f.b[49]);
}
template<int S> inline bool receiveAt(const uint32_t* p,int count,Frame& f,uint32_t sync){
    // Product signs are invariant to a constant phase. Allow two bad sync
    // bits and both IQ orientations, but always require a good payload CRC.
    if(count<=Active*S)return false;
    for(int phase=0;phase<4*S;phase+=2*S){
        uint32_t shift=0;
        for(int i=phase;i+3*Payload*S<count;i+=4*S){
            shift=(shift<<1)|(product(p[i],p[i+S])>0);
            if(i<phase+31*4*S)continue;
            uint32_t diff=shift^sync;
            // Majority of three is ambiguous with two errors. Use five.
            int votes=0;
            for(int j=0;j<5;j++)votes+=int((diff>>j)&1);
            bool inv=votes>=3;
            if(inv)diff=~diff;
            diff&=diff-1;
            if(diff&(diff-1))continue;
            for(int j=0;j<4;j++)f.b[j]=sync>>(24-8*j);
            // The coarse match may be any of the four transitions of the last
            // sync bit. Rank nearby chip phases using payload correlation.
            int best=-1,next=-1,score=0,second=0;
            for(int a=i;a<=i+5*S && a+3*Payload*S<count;a++){
                if(a<Header*S)continue;
                int quality=0;
                for(int k=0;k<32;k++){
                    int m=metric<S>(p+a+k*3*S);
                    quality+=m<0?-m:m;
                }
                if(quality>score){
                    next=best;second=score;best=a;score=quality;
                }else if(quality>second){next=a;second=quality;}
            }
            if(best>=0 && unpack<S>(p+best,inv,f))return true;
            if(next>=0 && unpack<S>(p+next,inv,f))return true;
        }
    }
    return false;
}
inline bool receive(const uint32_t* p,int count,Frame& f,Channel ch){
    return ch.sps()==4 ? receiveAt<4>(p,count,f,ch.sync())
                       : receiveAt<2>(p,count,f,ch.sync());
}
}
