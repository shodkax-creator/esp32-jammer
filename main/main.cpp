// SPDX-License-Identifier: AGPL-3.0-or-later
// Cardputer ADV, ESP32-JAMMER. One task owns the radio and its banks.
#include <M5Unified.h>
#include <driver/gpio.h>
#include <esp_cpu.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <errno.h>
#include <cstring>
extern "C" {
#include <esp_sdr/esp_sdr.h>
#include "rx_bandwidth.h"
void sdr_os_init(void);
}
#include "modem.hpp"

namespace {
using namespace sv;
auto& screen=M5.Display;
// A band is a UI selection. The modem and the radio only see native channels.
struct JamBand {
    // Bluetooth Classic spans 2402-2480 MHz; HOP's two 40 MHz halves cover it.
    int low=2402,width=80;
    bool hops() const {return width==80;}
    Channel carrier(int side=0) const {
        return hops()?Channel{low+(side?40:0),40}:Channel{low,width};
    }
    bool valid() const {
        return carrier().valid()&&(!hops()||carrier(1).valid());
    }
};
JamBand channel{},draft{};
int rxSide=0;
int64_t rxSince=0;
constexpr int64_t RxSearchUs=25000;
int entry=0,ndigits=0,volume=100;
// ESP32-S3 driver indices, not dBm. The boot selection is only applied on Enter.
constexpr int MaxTxStep=17;
int txStep=0,draftStep=MaxTxStep;
unsigned good=0,miss=0,late=0,errors=0;
bool editing=true,ready=false,tx=false;
int16_t pcm[3][Samples];
int slot=0,prev=-1;
int64_t lastPacket=0,pressedAt=0;
// In SET a fresh G0 press can only acknowledge an interruption.
enum class InterruptNotice { Hidden, Pending, Acknowledged };
InterruptNotice interruptNotice=InterruptNotice::Hidden;
constexpr int64_t G0DebounceUs=20000;
bool g0Raw=false,g0Stable=false;
int64_t g0ChangedAt=0;
uint32_t noiseState=0x6d2b79f5u;
bool txOpen=false;
// UI history for one button press. A later interruption is not a failed start.
bool txHasRun=false;
int txSide=0;
const char* status="Set start MHz";
bool dirty=true;
int64_t now(){return esp_timer_get_time();}
esp_sdr_rate iqRate(Channel c){
    return c.rate()==40 ? ESP_SDR_RATE_40MSPS : ESP_SDR_RATE_80MSPS;
}
// -ERANGE from set_freq / tx_loop_end_on only means the PLL's VCO cap code is
// outside the conservative window; the driver still tuned and locks (upstream
// treats -ERANGE as tuned). tx_loop_begin_on is different: there the driver
// ends the DAC session and restores the old frequency before returning
// -ERANGE, so callers of begin_on must require rc == 0.
bool tuned(int rc){return rc==0||rc==-ERANGE;}
bool supportsRate(Channel c){
    if(!c.valid())return false;
    const uint32_t hz=uint32_t(c.width)*c.sps()*1000000u;
    return esp_sdr_tx_rate_hz(iqRate(c))==hz && esp_sdr_rx_rate_hz(iqRate(c))==hz;
}
JamBand pending(){
    return {ndigits?entry:draft.low,draft.width};
}

void show(){
    // Wait for the driver before showing TX or claiming a return to RX.
    if(tx!=txOpen)return;
    JamBand c=editing?pending():channel;
    screen.setTextColor(tx?0xfd85:0x67fb,0);
    screen.setTextSize(2);
    screen.setCursor(0,0);
    screen.printf("ESP32-JAMMER %-5s",editing?"SET":tx?"TX":ready?"RX":"ERR");
    if(!editing&&!ready){
        screen.setTextColor(0xffff,0);screen.setTextSize(1);
        screen.setCursor(0,67);screen.printf("%-38s",status);
        dirty=false;return;
    }
    screen.setCursor(0,24);
    if(c.valid())screen.printf("%4d-%4d  %2d %s   ",c.low,c.low+c.width,c.width,c.hops()?"HOP":"MHz");
    else screen.printf("%5d  INVALID     ",c.low);
    screen.setTextColor(0xffff,0);screen.setTextSize(1);
    screen.setCursor(0,50);
    if(c.hops()&&c.valid())
        screen.printf("A %4d   B %4d   2x40 MHz  %-9s  ",c.carrier().center(),
                      c.carrier(1).center(),editing?"FASTLOCK":tx?"A > B":rxSide?"RX B":"RX A");
    else if(editing)screen.printf("Start %d..%d MHz    IQ %d MS/s       ",MinMHz,MaxMHz-c.width,c.carrier().rate());
    else screen.printf("LO %4d MHz   IQ %-3d MS/s              ",c.carrier().center(),c.carrier().rate());
    screen.setCursor(0,67);
    screen.printf("%-38s",status);
    screen.setCursor(0,84);
    if(editing&&interruptNotice!=InterruptNotice::Hidden){
        screen.printf("%-38s",interruptNotice==InterruptNotice::Pending?
                      "TX blocked in SET. G0: acknowledge":
                      "Acknowledged. TX blocked in SET.");
    }else if(editing)screen.printf("%-38s","Digits: MHz  Del: erase");
    else screen.printf("RX %-8u Lost %-7u Late %-8u",good,miss,late);
    screen.setCursor(0,101);
    screen.printf("%-38s",editing?"B:width Enter:apply T:test":
                  tx?"G0: stop   U: setup":"Press G0: TX on/off U: setup +/-: vol");
    screen.setCursor(0,118);
    if(!editing&&!tx)screen.printf("Volume %3d   %-25s",volume,"TX off");
    else{
        const int level=editing?draftStep:txStep;
        const bool maximum=level==MaxTxStep;
        if(maximum)screen.setTextColor(0xfd85,0);
        screen.printf("TX step %2d/%d  %-23s",level,MaxTxStep,
                      editing?(maximum?"MAX  -/= step  M: min":"-/= step  M: max"):"");
    }
    dirty=false;
}
void startupError(const char* msg){
    // No input loop is available after a fatal initialization failure.
    editing=ready=false;status=msg;
    screen.fillScreen(0);show();
}

// ADV keyboard, TCA8418 event FIFO. G0 is a separate physical toggle input.
bool keyInit(){
    auto& bus=M5.In_I2C;
    if(!bus.writeRegister8(0x34,0x1d,0x7f,400000)||
       !bus.writeRegister8(0x34,0x1e,0xff,400000)||
       !bus.writeRegister8(0x34,0x1f,0,400000))return false;
    for(int j=0;j<10;j++)if(!bus.readRegister8(0x34,4,400000))break;
    return true;
}
char key(){
    uint8_t e=0;
    if(!M5.In_I2C.readRegister(0x34,4,&e,1,400000))return '!';
    if(!(e&128))return 0;
    int pos=(e&127)-1;
    if(pos<0||pos>=70||pos%10>=8)return 0;
    int x=2*(pos/10)+(pos%10>=4),y=pos%10%4;
    if(y==0)return " 1234567890-=<"[x];
    if(y==1&&x==7)return 'u';
    if(y==1&&x==5)return 't';
    if(y==3&&x==7)return 'b';
    if(y==3&&x==9)return 'm';
    if(y==2&&x==13)return '\n';
    return 0;
}
bool held(){return gpio_get_level(GPIO_NUM_0)==0;}
// A press observed before the mode change belongs to the old screen.
// Consume it even if the debounce interval has not elapsed yet.
void syncG0OnEntry(){
    const bool raw=held();
    if(raw||g0Raw){
        g0Stable=true;g0Raw=raw;g0ChangedAt=now();
    }
}
// Debounce the active-low G0 input and report only a fresh press edge.
bool pollG0Press(){
    const bool raw=held();
    if(raw!=g0Raw){g0Raw=raw;g0ChangedAt=now();return false;}
    if(raw==g0Stable)return false;
    if(now()-g0ChangedAt<G0DebounceUs)return false;
    g0Stable=raw;
    return raw;
}
void closeAudio(){
    M5.Speaker.end();
}
bool endNoise(uint32_t restoreMhz){
    if(!txOpen)return true;
    txOpen=false;
    return tuned(esp_sdr_tx_loop_end_on(restoreMhz));
}
void setupScreen(const char* msg,InterruptNotice notice=InterruptNotice::Hidden){
    tx=ready=false;
    // U and keyboard failures can interrupt an open session between ticks.
    if(txOpen&&!endNoise(esp_sdr_get_freq())){
        msg="RX restore failed";
        notice=InterruptNotice::Hidden;
    }
    closeAudio();
    editing=true;entry=ndigits=0;draft=channel;draftStep=txStep;status=msg;dirty=true;
    interruptNotice=notice;
    if(notice==InterruptNotice::Pending)syncG0OnEntry();
}
void txStartFailed(){
    // A nonzero return alone does not identify a PLL fault.
    if(txHasRun)setupScreen("TX interrupted",InterruptNotice::Pending);
    else setupScreen("TX start failed");
}
void listen(){
    tx=false;
    closeAudio();
    auto spk=M5.Speaker.config();spk.task_pinned_core=0;M5.Speaker.config(spk);
    if(!M5.Speaker.begin()){setupScreen("Speaker failed");return;}
    M5.Speaker.setVolume(volume);
    syncG0OnEntry();
    prev=-1;slot=0;errors=0;ready=true;editing=false;dirty=true;
    rxSince=now();
    status="Listening";
}
// Offline loopback only. The test owns its local signal, codec and heap buffer.
// It never touches the speaker, SDR banks or the live sequence.
bool selfTest(Channel c){
    if(!editing||ready||tx||!c.valid())return false;
    const int n=words(c);
    auto* buf=static_cast<uint32_t*>(heap_caps_malloc(n*sizeof(uint32_t),MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT));
    if(!buf){status="Noise test: not enough RAM";return false;}
    int16_t input[2*Samples],decoded[Samples];
    uint32_t state=0x5bc23a19u;
    uint64_t energy=0,error=0;
    Codec test;
    int passed=0;
    for(;passed<100;passed++){
        // A reproducible one-second audio fixture. Each frame represents 10 ms.
        for(auto& sample:input){
            state^=state<<13;state^=state>>17;state^=state<<5;
            sample=int16_t(int(state>>19)-4096);
        }
        Frame before,after;
        test.encode(before,uint8_t(220+passed),input,c);
        modulate(before,buf,c);
        for(int i=0;i<n;i++)buf[i]=((buf[i]&1023)<<10)|(buf[i]>>10);
        if(!receive(buf,n,after,c)||memcmp(before.b,after.b,Bytes))break;
        Codec::decode(after,decoded);
        for(int i=0;i<Samples;i++){
            const int ref=(int(input[2*i])+input[2*i+1])/2;
            const int delta=ref-int(decoded[i]);
            energy+=uint32_t(ref*ref);
            error+=uint32_t(delta*delta);
        }
        if((passed+1)%10==0)vTaskDelay(1);
    }
    heap_caps_free(buf);
    if(passed!=100){status="Noise: frame / CRC failed (no RF)";return false;}
    if(!energy||error>=energy){status="Noise: decode failed (no RF)";return false;}
    status="Noise 100/100 OK (RAM only, no RF)";
    return true;
}
void configure(char k){
    if(!k)return;
    if(k=='!'){setupScreen("Keyboard I2C error");return;}
    if(k=='u'&&!editing){setupScreen("Set start MHz");return;}
    if(tx||txOpen)return;
    dirty=true;
    if(editing){
        interruptNotice=InterruptNotice::Hidden;
        if(k>='0'&&k<='9'&&ndigits<5){entry=entry*10+k-'0';ndigits++;}
        if(k=='<'&&ndigits){entry/=10;ndigits--;}
        if(k=='b')draft.width=draft.width==80?10:2*draft.width;
        if(k=='-'||k=='=')draftStep=clip(draftStep+(k=='='?1:-1),0,MaxTxStep);
        if(k=='m')draftStep=draftStep==MaxTxStep?0:MaxTxStep;
        JamBand c=pending();
        if(ndigits>4||!c.valid()){status="Invalid start frequency";return;}
        const Channel primary=c.carrier();
        if(k=='t'){
            status="White noise test in RAM (no RF)";show();
            selfTest(primary);dirty=true;return;
        }
        if(!supportsRate(primary)){status="TX / RX rate unavailable";return;}
        if(k!='\n'){
            status=(k=='-'||k=='='||k=='m')?"TX step selected. Enter to apply":"Set start MHz";
            return;
        }
        // Use the S3 receiver calibration curve in ESPARGOS/esp-sdr.
        // Leave extra room for pulse roll-off. This does not set TX bandwidth.
        esp_sdr_fastlock_reset();
        esp_sdr_fastlock_enable(1);
        // Cache both PLL profiles in RX, ending on A. No first-use search in TX.
        if(c.hops()&&!tuned(esp_sdr_set_freq(c.carrier(1).center()))){
            status="HOP B RX tune failed";return;
        }
        if(!tuned(esp_sdr_set_freq(primary.center()))){status="RX tune failed";return;}
        if(esp_sdr_rx_set_lpf(rx_bandwidth_dcap(primary.width*5/4))){
            status="RX filter failed";return;
        }
        if(esp_sdr_tx_set_gain(draftStep)){status="TX step rejected";return;}
        txStep=draftStep;
        channel=draft=c;entry=ndigits=0;
        good=miss=late=0;
        rxSide=0;
        listen();
    }else if(k=='-'||k=='='){
        volume=clip(volume+(k=='='?10:-10),0,210);
        M5.Speaker.setVolume(volume);
    }
}
void talk(){
    if(!ready||tx)return;
    closeAudio();
    tx=true;slot=0;pressedAt=now();dirty=true;txOpen=false;txSide=0;
    const uint32_t seed=0x6d2b79f5u^uint32_t(pressedAt);
    noiseState=seed?seed:0x6d2b79f5u;
    status=channel.hops()?"Noise 100%   2x40 HOP  G0: stop":"Noise 100%   No ACK   G0: stop";
}

// Full-scale complex white noise in the three DAC banks: 10-bit I and Q
// uniform over the full converter range.
void fillNoiseBank(uint32_t* bank,size_t n){
    uint32_t s=noiseState;
    for(size_t i=0;i<n;i++){
        s^=s<<13;s^=s>>17;s^=s<<5;
        bank[i]=s&0xfffffu;
    }
    noiseState=s;
}
bool stageNoise(){
    for(int i=0;i<3;i++){
        size_t capacity=0;
        uint32_t* bank=esp_sdr_tx_loop_buf(i,&capacity);
        if(!bank||capacity<BankWords)return false;
        fillNoiseBank(bank,BankWords);
    }
    return true;
}
bool talking(){return tx;}
struct NoiseChunk { uint32_t slots; };
// Three banks are 46 080 samples. About 10 ms per call keeps the display live
// and lets HOP alternate the two 40 MHz halves while slots play back to back.
enum esp_sdr_tx_slot noiseSlot(void* user,uint32_t k,uint32_t){
    const auto* run=static_cast<const NoiseChunk*>(user);
    if(pollG0Press()&&tx){tx=false;dirty=true;}
    if(!talking()||k+1>=run->slots)return ESP_SDR_TX_SLOT_STOP;
    return ESP_SDR_TX_SLOT_PLAY;
}
void sendAudio(){
    if(!talking()){
        if(!endNoise(channel.carrier(txSide).center())){setupScreen("RX restore failed");return;}
        rxSide=txSide;listen();return;
    }
    const Channel c=channel.carrier(txSide);
    if(!txOpen){
        if(esp_sdr_tx_loop_begin_on(iqRate(c),c.center())!=0){
            txStartFailed();return;
        }
        esp_sdr_tx_cpu_own();
        txOpen=true;
        if(!stageNoise()){
            if(!endNoise(c.center())){setupScreen("RX restore failed");return;}
            setupScreen("DAC bank error");return;
        }
        if(!talking()){
            if(!endNoise(c.center())){setupScreen("RX restore failed");return;}
            rxSide=txSide;listen();return;
        }
    }
    const uint32_t slots=c.rate()==80?53u:27u;
    NoiseChunk run{slots};
    const size_t counts[3]={BankWords,BankWords,BankWords};
    esp_sdr_tx_stream_stats stats{};
    const int rc=esp_sdr_tx_fire_stream(counts,esp_cpu_get_cycle_count()+240*65,noiseSlot,&run,&stats);
    if(rc){
        if(!endNoise(c.center())){setupScreen("RX restore failed");return;}
        rxSide=txSide;
        setupScreen(rc==-ETIME?"Noise TX late":"TX stream failed");return;
    }
    txHasRun=true;
    if(!talking()){
        if(!endNoise(c.center())){setupScreen("RX restore failed");return;}
        rxSide=txSide;listen();return;
    }
    if(channel.hops()){
        const int next=1-txSide;
        const Channel nc=channel.carrier(next);
        if(!endNoise(nc.center())){setupScreen("RX restore failed");return;}
        rxSide=next;
        if(esp_sdr_tx_loop_begin_on(iqRate(nc),nc.center())!=0){
            txStartFailed();return;
        }
        esp_sdr_tx_cpu_own();
        txOpen=true;txSide=next;
        if(!talking()){
            if(!endNoise(nc.center())){setupScreen("RX restore failed");return;}
            rxSide=next;listen();return;
        }
    }
}
void receiveAudio(){
    // Each half carries the complete stream. Stay on a usable one and look
    // on the other only when fresh, CRC-valid frames stop arriving.
    if(channel.hops()&&now()-rxSince>=RxSearchUs){
        const int next=1-rxSide;
        if(!tuned(esp_sdr_set_freq(channel.carrier(next).center()))){
            setupScreen("HOP RX tune failed");return;
        }
        rxSide=next;rxSince=now();
    }
    const Channel c=channel.carrier(rxSide);
    esp_sdr_rx_burst burst{};
    const size_t n=3*words(c);
    int rc=esp_sdr_rx_capture_at(iqRate(c),n,&burst,0,0,nullptr);
    if(rc||!burst.words||burst.count!=n){
        late++;
        if(++errors>=10)setupScreen("IQ capture failed");
        return;
    }
    errors=0;
    Frame f;
    if(!receive(burst.words,int(n),f,c))return;
    const int id=f.b[4];
    int64_t t=now();
    if(t-lastPacket>200000)prev=-1;
    if(prev>=0){
        int delta=(id-prev)&255;
        if(!delta||delta>=128)return;
        miss+=delta-1;
    }
    prev=id;lastPacket=rxSince=t;good++;
    if(M5.Speaker.isPlaying(0)>=2){late++;return;}
    Codec::decode(f,pcm[slot]);
    if(!M5.Speaker.playRaw(pcm[slot],Samples,8000,false,1,0,false)){
        setupScreen("Playback failed");return;
    }
    slot=(slot+1)%3;
}
void stepPTT(){
    if(!pollG0Press())return;
    if(!ready){
        if(editing&&interruptNotice==InterruptNotice::Pending){
            interruptNotice=InterruptNotice::Acknowledged;
            dirty=true;
        }
        return;
    }
    if(!tx)txHasRun=false;
    if(tx){tx=false;dirty=true;return;}
    talk();
}
void pollControls(int64_t& nextKey){
    if(now()>=nextKey){configure(key());nextKey=now()+5000;}
    stepPTT();
}
bool initRadio(){
    sdr_os_init();
    return esp_sdr_init()==0&&esp_sdr_tx_set_lpf(0,0)==0&&esp_sdr_tx_set_gain(0)==0;
}
void run(void*){
    if(!initRadio()){
        startupError("SDR init failed");vTaskDelete(nullptr);return;
    }
    int64_t nextKey=0,nextDraw=0;
    while(true){
        pollControls(nextKey);
        if(dirty||(!editing&&now()>=nextDraw)){show();nextDraw=now()+500000;}
        if(tx||txOpen)sendAudio();
        else if(ready)receiveAudio();
        else vTaskDelay(5);
    }
}
}
#ifdef ARDUINO
void jammerSetup(){
#else
extern "C" void app_main(){
#endif
    auto cfg=M5.config();
    cfg.fallback_board=m5::board_t::board_M5CardputerADV;
    cfg.internal_mic=false;
    cfg.internal_spk=true;
    M5.begin(cfg);
    screen.setRotation(1);screen.fillScreen(0);screen.setTextWrap(false);
    gpio_set_direction(GPIO_NUM_0,GPIO_MODE_INPUT);gpio_pullup_en(GPIO_NUM_0);
    if(!keyInit()){startupError("ADV keyboard not found");return;}
    if(xTaskCreatePinnedToCore(run,"jammer",12288,nullptr,5,nullptr,1)!=pdPASS){
        startupError("No RAM for SDR task");
    }
}
