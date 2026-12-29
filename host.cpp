// SPDX-License-Identifier: AGPL-3.0-or-later
#include "main/modem.hpp"
#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#if !__STDC_HOSTED__
extern "C" void* memset(void* out,int value,size_t size){
    for(size_t n=0;n<size;n++)static_cast<uint8_t*>(out)[n]=uint8_t(value);
    return out;
}
#endif
#else
#define API extern "C"
#endif
API int center(int low,int width){
    sv::Channel ch{low,width};
    return ch.valid()?ch.center():0;
}
API int tx(const int16_t* pcm,uint32_t* dst,int seq,int width){
    sv::Channel ch{2400,width};
    if(!ch.valid())return 0;
    sv::Codec c;
    sv::Frame f;
    c.encode(f,seq,pcm,ch);
    sv::modulate(f,dst,ch);
    return sv::words(ch);
}
API int rx(const uint32_t* src,int n,int16_t* pcm,int width){
    sv::Channel ch{2400,width};
    sv::Frame f;
    if(!ch.valid() || !sv::receive(src,n,f,ch))return -1;
    sv::Codec::decode(f,pcm);
    return f.b[4];
}
