// Host-only test doubles for M5, IDF and the RF banks.
// The driver declarations are taken from the actual NoModem headers.
#include <stdint.h>
#include <stddef.h>
extern "C" {
#include <esp_sdr/esp_sdr.h>
int _fltused=1;
}
#define EIO 5
#define ETIME 62
#define ERANGE 34
enum {GPIO_NUM_0,GPIO_MODE_INPUT,pdPASS};
namespace m5{enum class board_t{board_M5CardputerADV};}
static bool down=false;
static int64_t clockUs=0;
static int keyboard=0;
static bool pllOk=true,restoreOk=true,rxOk=true,rxFilterOk=true;
static int expectWidth=20,lpf=-1;
static int rxCaptures=0;
static bool rateAvailable=true;
static int driverStep=0,expectedStep=0,gainCalls=0;
static bool rejectStep=false,rangeTune=false,rangeBegin=false,rangeEnd=false;
static int starts=0,stops=0,played=0,streamErr=0,lo=0,lastStreamSlots=0;
static uint32_t banks[3][16384];
static int warmA=0,warmB=0,rejectTune=0;
static int muted=0,readingBanks=0;
static bool owned=false,orderOk=true,bankFail=false;
static int txLpfA=-1,txLpfB=-1;
static bool fast=false;
static void (*beginHook)()=nullptr;
enum {MALLOC_CAP_INTERNAL=1,MALLOC_CAP_8BIT=2};
static uint32_t scratch[5122];
static int allocations=0,frees=0,scratchSize=0;
static bool memoryAvailable=true,guardsOk=true;
static void* heap_caps_malloc(size_t bytes,unsigned caps){
    if(!memoryAvailable||allocations!=frees||caps!=3||
       (bytes!=2560*4&&bytes!=5120*4))return nullptr;
    scratchSize=int(bytes/4);
    scratch[0]=scratch[scratchSize+1]=0x1234fedc;
    allocations++;
    return scratch+1;
}
static void heap_caps_free(void* p){
    if(p!=scratch+1||scratch[0]!=0x1234fedc||scratch[scratchSize+1]!=0x1234fedc)guardsOk=false;
    frees++;
}
static int gpio_get_level(int){return !down;}
static void gpio_set_direction(int,int){}
static void gpio_pullup_en(int){}
static int64_t esp_timer_get_time(){return clockUs;}
static unsigned esp_cpu_get_cycle_count(){return 0;}
static void vTaskDelay(int i){clockUs+=1000*i;}
static void vTaskDelete(void*){}
static int xTaskCreatePinnedToCore(...){return pdPASS;}
struct Mock{
    struct Cfg{int task_pinned_core;bool internal_mic,internal_spk;m5::board_t fallback_board;};
    Cfg config(){return {};}
    void config(Cfg){}
    bool begin(...){return true;}
    void end(){}
    void setRotation(int){}
    void setTextWrap(bool){}
    void setVolume(int){}
    void fillScreen(int){heading=message=hint=footer="";displayVolume=-1;}
    void setTextColor(int,int){}
    void setTextSize(int){}
    int row=0,displayVolume=-1;
    const char *heading="",*message="",*hint="",*footer="";
    void setCursor(int,int y){row=y;}
    void printf(const char*,const char* text){
        if(row==0)heading=text;
        if(row==67)message=text;
        if(row==84)hint=text;
    }
    void printf(const char*,int value,const char* text){
        if(row==118){displayVolume=value;footer=text;}
    }
    void printf(const char*,...){}
    void print(const char*){}
    bool writeRegister8(...){return true;}
    int readRegister8(...){return 0;}
    bool readRegister(int,int,uint8_t* e,int,int){
        if(keyboard<0)return false;
        *e=keyboard;return true;
    }
    int isPlaying(int){return 0;}
    bool playRaw(...){played++;return true;}
};
struct Board:Mock {Mock Display,Speaker,In_I2C;} M5;
extern "C" void sdr_os_init(){}
int esp_sdr_init(){return 0;}
int esp_sdr_tx_set_gain(int v){
    ++gainCalls;
    if(rejectStep||v<0||v>17||starts!=stops)return -1;
    driverStep=v;
    return 0;
}
void esp_sdr_fastlock_reset(){fast=false;warmA=warmB=0;}
void esp_sdr_fastlock_enable(int on){fast=on!=0;}
int esp_sdr_set_freq(uint32_t f){
    if(!pllOk||int(f)==rejectTune||!fast||starts!=stops)return -1;
    lo=int(f);
    if(expectWidth==80){
        if(!warmB)warmB=lo;
        else if(!warmA)warmA=lo;
        else if(lo!=warmB&&lo!=warmA)return -1;
    }
    return rangeTune?-ERANGE:0;
}
int esp_sdr_rx_set_lpf(int code){lpf=code;return rxFilterOk?0:-EIO;}
int esp_sdr_tx_set_lpf(int code_a,int code_b){txLpfA=code_a;txLpfB=code_b;return 0;}
esp_sdr_rate expectedRate(){return expectWidth>=40?ESP_SDR_RATE_80MSPS:ESP_SDR_RATE_40MSPS;}
uint32_t esp_sdr_rx_rate_hz(esp_sdr_rate r){return r==ESP_SDR_RATE_40MSPS?40000000u:80000000u;}
uint32_t esp_sdr_tx_rate_hz(esp_sdr_rate r){return rateAvailable?esp_sdr_rx_rate_hz(r):0;}
uint32_t esp_sdr_get_freq(){return uint32_t(lo);}
int esp_sdr_tx_loop_begin_on(esp_sdr_rate r,uint32_t f){
    if(r!=expectedRate()||stops!=starts||driverStep!=expectedStep)return -1;
    if(expectWidth==80){
        if(!fast||!warmA||warmB-warmA!=40)return -1;
        if(int(f)!=warmA&&int(f)!=warmB)return -1;
    }
    lo=int(f);
    if(beginHook)beginHook();
    starts++;
    owned=false;
    if(rangeBegin){stops++;owned=true;return -ERANGE;}
    return 0;
}
int esp_sdr_tx_loop_end_on(uint32_t f){
    if(starts!=stops+1)return -1;
    stops++;
    owned=true;
    if(!restoreOk)return -1;
    lo=int(f);
    return rangeEnd?-ERANGE:0;
}
void esp_sdr_tx_cpu_own(){owned=true;}
uint32_t* esp_sdr_tx_loop_buf(int n,size_t* sz){
    if(!owned)orderOk=false;
    readingBanks++;*sz=bankFail?0:16384;return banks[n];
}
int esp_sdr_tx_fire_stream(const size_t c[3],uint32_t,esp_sdr_tx_slot_fn_t fn,void* user,
                           struct esp_sdr_tx_stream_stats* st){
    if(!st)return -1;
    *st={};
    if(streamErr)return streamErr;
    if(!owned)orderOk=false;
    if(starts!=stops+1||driverStep!=expectedStep||!fn)return -1;
    if(c[0]!=15360||c[1]!=15360||c[2]!=15360)return -1;
    const int64_t slotUs=(expectWidth==40||expectWidth==80)?192:384;
    for(uint32_t k=0;;k++){
        if(k>=10000)return -1;
        clockUs+=slotUs;
        st->played++;
        const auto next=fn(user,k,0);
        if(next==ESP_SDR_TX_SLOT_STOP)break;
        if(next==ESP_SDR_TX_SLOT_SKIP){st->skipped++;continue;}
        if(next!=ESP_SDR_TX_SLOT_PLAY)return -1;
    }
    lastStreamSlots=int(st->played);
    owned=true; // STOP hands the banks back to the CPU
    return 0;
}
int esp_sdr_rx_capture_at(esp_sdr_rate r,size_t count,esp_sdr_rx_burst* s,uint64_t,uint32_t,uint64_t*){
    ++rxCaptures;
    if(!rxOk||r!=expectedRate()||count!=(expectWidth==10?15360u:7680u)||starts!=stops)return -1;
    // Unaligned capture of a packet train from the last staged frame.
    for(size_t k=0;k<count;k++){
        uint32_t w=banks[2][(k+719)%15360];
        banks[0][k]=muted==lo?0:((w&1023)<<10)|(w>>10);
    }
    s->words=banks[0];s->count=count;
    return 0;
}
extern "C" void* memcpy(void* d,const void* s,size_t n){
    for(size_t i=0;i<n;i++)((unsigned char*)d)[i]=((const unsigned char*)s)[i];
    return d;
}
extern "C" void* memset(void* d,int b,size_t n){
    for(size_t i=0;i<n;i++)((unsigned char*)d)[i]=b;
    return d;
}
extern "C" int memcmp(const void* a,const void* b,size_t n){
    for(size_t i=0;i<n;i++)if(((const uint8_t*)a)[i]!=((const uint8_t*)b)[i])return 1;
    return 0;
}
#include "main/main.cpp"
#define CHECK(c) if(!(c))return __LINE__
static bool sameText(const char* a,const char* b){
    while(*a&&*a==*b){a++;b++;}
    return *a==*b;
}
static void pressG0(){
    down=true;stepPTT();
    clockUs+=G0DebounceUs+1;stepPTT();
}
static void releaseG0(){
    down=false;stepPTT();
    clockUs+=G0DebounceUs+1;stepPTT();
}
static void clickG0(){
    pressG0();releaseG0();
}
static void injectFrame(uint8_t id,Channel c){
    int16_t input[2*Samples];
    uint32_t state=0x12345678u+id;
    for(int i=0;i<2*Samples;i++){
        state^=state<<13;state^=state>>17;state^=state<<5;
        input[i]=int16_t(int(state>>19)-4096);
    }
    Codec enc;Frame f;
    enc.encode(f,id,input,c);
    const int n=words(c);
    for(int j=0;j<BankWords;j+=n)modulate(f,banks[2]+j,c);
}
static int signed10(uint32_t v){
    int x=int(v&1023);
    return x>=512?x-1024:x;
}
extern "C" __declspec(dllexport) int smoke(){
    keyboard=128+38;CHECK(key()=='b');
    keyboard=128+48;CHECK(key()=='m');
    keyboard=128+26;CHECK(key()=='t');
    keyboard=128+67;CHECK(key()=='\n');
    keyboard=128+36;CHECK(key()=='u');
    keyboard=128+52;CHECK(key()==0);
    keyboard=128+55;CHECK(key()=='-');
    keyboard=128+61;CHECK(key()=='=');
    keyboard=38;CHECK(!key());
    auto chooseWidth=[&](int width){
        if(!editing)configure('u');
        while(pending().width!=width)configure('b');
    };
    // Bluetooth Classic 2402-2480 MHz is selected by default as two HOP halves.
    CHECK(channel.low==2402&&channel.width==80&&draft.low==2402&&draft.width==80);
    CHECK(channel.valid()&&channel.hops()&&channel.carrier().center()==2422&&channel.carrier(1).center()==2462);
    // RAM-only noise self-test, no radio or speaker I/O.
    rateAvailable=false;
    for(int index=0;index<4;index++){
        configure('t');stepPTT();
        CHECK(!memcmp(status,"Noise 100/100 OK",16));
        CHECK(guardsOk&&allocations==index+1&&allocations==frees);
        CHECK(scratchSize==(pending().width==10?5120:2560));
        CHECK(editing&&!tx&&!ready&&!starts&&!stops&&!gainCalls&&!lo);
        CHECK(!readingBanks&&!rxCaptures&&!played);
        configure('b');
    }
    CHECK(pending().width==80);
    memoryAvailable=false;configure('t');
    CHECK(!memcmp(status,"Noise test: not enough RAM",26));
    CHECK(allocations==4&&frees==4&&!readingBanks&&!starts&&editing);
    memoryAvailable=true;rateAvailable=true;
    // TX step selection is applied only by Enter, and 17 is the maximum.
    CHECK(txStep==0&&draftStep==17&&MaxTxStep==17);
    configure('=');CHECK(draftStep==17&&!starts&&!gainCalls);
    configure('m');CHECK(draftStep==0);
    configure('-');CHECK(draftStep==0);
    configure('=');CHECK(draftStep==1);
    configure('m');CHECK(draftStep==17);
    CHECK(txStep==0&&!driverStep&&!gainCalls);
    configure('t');CHECK(!starts&&selfTest(pending().carrier()));
    CHECK(!gainCalls);
    expectWidth=80;rejectStep=true;configure('\n');
    CHECK(editing&&!ready&&!tx&&!txStep&&!driverStep&&!starts);
    rejectStep=false;
    configure('\n');CHECK(ready&&driverStep==17&&txStep==17&&!tx&&!txOpen&&!starts);
    CHECK(lo==2422&&warmA==2422&&warmB==2462);
    const int priorAllocations=allocations;
    configure('t');CHECK(!selfTest(channel.carrier())&&allocations==priorAllocations);
    stepPTT();CHECK(!tx&&!starts);
    configure('m');CHECK(txStep==17&&draftStep==17);
    configure('u');configure('m');CHECK(draftStep==0&&txStep==17);
    while(pending().width!=20)configure('b');
    for(char c:"2762")configure(c);
    configure('\n');CHECK(editing&&!ready&&!starts);
    for(int i=0;i<4;i++)configure('<');
    for(char c:"2760")configure(c);
    expectWidth=20;configure('\n');
    CHECK(ready&&!tx&&lo==2770&&lpf==24);
    CHECK(driverStep==0&&txStep==0&&volume==100);
    configure('=');CHECK(volume==110&&!driverStep&&!txStep&&!draftStep);
    show();CHECK(sameText(screen.heading,"RX")&&sameText(screen.footer,"TX off"));
    CHECK(screen.displayVolume==110);
    configure('-');CHECK(volume==100);
    // G0 already held while applying does not count as a new press.
    configure('u');
    down=true;stepPTT();clockUs+=G0DebounceUs+1;stepPTT();
    expectWidth=20;configure('\n');CHECK(ready&&!tx&&!starts);
    stepPTT();CHECK(!tx&&!starts);
    releaseG0();CHECK(ready&&!tx&&!starts);
    // A press that starts in SET must not finish debouncing in RX.
    configure('u');
    down=true;stepPTT();clockUs+=G0DebounceUs/2;
    configure('\n');clockUs+=G0DebounceUs;stepPTT();
    CHECK(ready&&!tx&&!txOpen&&!starts);
    releaseG0();
    // The first observation of a held key may be inside the Enter handler.
    configure('u');down=true;configure('\n');
    stepPTT();clockUs+=G0DebounceUs+1;stepPTT();
    CHECK(ready&&!tx&&!txOpen&&!starts);
    releaseG0();
    // Toggle G0 starts TX and releasing it keeps TX running.
    clickG0();CHECK(tx&&!txOpen&&starts==0);
    const int startAllocations=allocations;
    CHECK(!selfTest(channel.carrier())&&allocations==startAllocations);
    int banksBefore=readingBanks;
    sendAudio();
    CHECK(tx&&txOpen&&starts==1&&stops==0&&lastStreamSlots==27&&readingBanks==banksBefore+3);
    CHECK(orderOk);
    int imin=1023,imax=-1024,qmin=1023,qmax=-1024;
    for(int b=0;b<3;b++)for(int i=0;i<BankWords;i++){
        const uint32_t w=banks[b][i];
        CHECK((w&~0xfffffu)==0);
        const int ii=signed10(w),qq=signed10(w>>10);
        if(ii<imin)imin=ii;
        if(ii>imax)imax=ii;
        if(qq<qmin)qmin=qq;
        if(qq>qmax)qmax=qq;
    }
    CHECK(imin<-400&&imax>400&&qmin<-400&&qmax>400);
    CHECK(banks[0][0]!=banks[0][1]||banks[0][1]!=banks[0][2]);
    // No 10 ms idle gap: the next call immediately streams another chunk.
    sendAudio();
    CHECK(tx&&txOpen&&starts==1&&stops==0&&lastStreamSlots==27&&readingBanks==banksBefore+3);
    // No 30 s auto-stop: TX stays on while G0 is released until the next press.
    clockUs+=60000000;
    sendAudio();CHECK(tx&&txOpen&&starts==1&&stops==0);
    clickG0();CHECK(!tx&&txOpen&&ready);
    sendAudio();
    CHECK(!tx&&ready&&!txOpen&&starts==stops&&stops==1&&rxSide==0);
    // A second press during a playing chunk stops the stream promptly.
    clickG0();CHECK(tx&&!txOpen);
    sendAudio();CHECK(tx&&txOpen&&starts==2&&stops==1);
    int stopsBefore=stops;
    down=true;stepPTT();clockUs+=12000;
    sendAudio();
    CHECK(!tx&&ready&&!txOpen&&starts==stops&&stops==stopsBefore+1);
    releaseG0();CHECK(ready&&!tx);
    // A bounce shorter than the debounce interval is ignored.
    down=true;stepPTT();
    clockUs+=5000;stepPTT();
    down=false;stepPTT();
    clockUs+=G0DebounceUs+1;stepPTT();
    CHECK(!tx&&ready);
    // Toggle off before any DAC slot is opened just returns to RX.
    clickG0();CHECK(tx&&!txOpen);
    clickG0();CHECK(!tx&&ready);
    sendAudio();CHECK(ready&&!tx&&!txOpen&&starts==stops);
    // Stopping during the PLL retune before the first stream chunk.
    beginHook=[](){tx=false;};
    stopsBefore=stops;
    clickG0();CHECK(tx&&!txOpen);
    sendAudio();
    CHECK(!tx&&ready&&!txOpen&&starts==stops&&stops==stopsBefore+1);
    beginHook=nullptr;
    // Receiver path still decodes and plays frames into the speaker.
    good=played=miss=0;prev=-1;slot=0;
    injectFrame(7,channel.carrier());
    receiveAudio();CHECK(good==1&&played==1&&!miss&&prev==7);
    injectFrame(10,channel.carrier());
    receiveAudio();CHECK(good==2&&played==2&&miss==2&&prev==10);
    // Setup and input failure must close an open session exactly once.
    for(int i=0;i<3;i++){
        clickG0();sendAudio();CHECK(txOpen);
        const int before=stops;
        if(i==1)restoreOk=false;
        int64_t nextKey=0;
        keyboard=128+52;pollControls(nextKey);
        CHECK(txOpen);
        clockUs=nextKey;
        keyboard=i==2?-1:128+36;pollControls(nextKey);keyboard=0;
        CHECK(editing&&!ready&&!tx&&!txOpen&&stops==starts&&stops==before+1);
        if(i==1)CHECK(sameText(status,"RX restore failed"));
        if(i==2)CHECK(sameText(status,"Keyboard I2C error"));
        restoreOk=true;configure('\n');CHECK(ready&&!tx&&!txOpen);
    }
    // Stream errors close the session and show SET.
    clickG0();streamErr=-ETIME;sendAudio();
    CHECK(editing&&!ready&&!tx&&!txOpen&&stops==starts);
    CHECK(!memcmp(status,"Noise TX late",13));
    streamErr=0;expectWidth=20;configure('\n');CHECK(ready);
    clickG0();streamErr=-1;sendAudio();
    CHECK(editing&&!ready&&!tx&&!txOpen&&stops==starts);
    CHECK(sameText(status,"TX stream failed"));
    streamErr=0;expectWidth=20;configure('\n');CHECK(ready);
    // Bank staging failure closes the just-opened session before returning to SET.
    clickG0();CHECK(tx&&!txOpen);
    bankFail=true;stopsBefore=stops;sendAudio();
    CHECK(editing&&!ready&&!tx&&!txOpen&&starts==stops&&stops==stopsBefore+1);
    CHECK(!memcmp(status,"DAC bank error",14));
    bankFail=false;expectWidth=20;configure('\n');CHECK(ready);
    CHECK(orderOk);
    // PLL failure on Enter and RX restore failure on stop.
    configure('u');pllOk=false;configure('\n');CHECK(editing&&!ready);
    CHECK(sameText(status,"RX tune failed"));
    pllOk=true;rxFilterOk=false;configure('\n');
    CHECK(editing&&!ready&&sameText(status,"RX filter failed"));
    rxFilterOk=true;expectWidth=20;configure('\n');CHECK(ready);
    clickG0();CHECK(tx&&!txOpen);
    sendAudio();CHECK(tx&&txOpen&&starts==stops+1);
    restoreOk=false;
    clickG0();CHECK(!tx&&ready);
    sendAudio();
    CHECK(editing&&!ready&&!tx&&!txOpen&&stops==starts);
    restoreOk=true;expectWidth=20;configure('\n');CHECK(ready);
    // -ERANGE from set_freq / loop_end_on is only a PLL window warning. From
    // loop_begin_on the driver has already ended the session, so it is a failure.
    rangeTune=true;configure('u');expectWidth=20;configure('\n');CHECK(ready);
    rangeEnd=true;
    clickG0();CHECK(tx&&!txOpen);
    sendAudio();CHECK(tx&&txOpen&&starts==stops+1);
    clickG0();CHECK(!tx&&txOpen&&ready);
    sendAudio();CHECK(ready&&!tx&&!txOpen&&starts==stops);
    rangeEnd=false;
    show();CHECK(sameText(screen.heading,"RX"));
    clickG0();CHECK(tx&&!txOpen);
    show();CHECK(sameText(screen.heading,"RX")&&dirty);
    rangeBegin=true;sendAudio();
    CHECK(editing&&!ready&&!tx&&!txOpen&&starts==stops);
    show();CHECK(sameText(screen.heading,"SET")&&sameText(screen.message,"TX start failed"));
    rangeBegin=false;rangeTune=false;
    expectWidth=20;configure('\n');CHECK(ready);
    // IQ capture errors also return to SET after ten failures.
    rxOk=false;for(int i=0;i<10;i++)receiveAudio();
    CHECK(editing&&!ready&&stops==starts);rxOk=true;
    rateAvailable=false;expectWidth=20;configure('\n');CHECK(editing&&!ready);
    rateAvailable=true;configure('\n');CHECK(ready);
    // All 54 combinations of width (10/20/40) and TX step (0..17).
    for(int width=10;width<=40;width*=2){
        for(int level=0;level<=MaxTxStep;level++){
            chooseWidth(width);
            for(char c:"2430")configure(c);
            while(draftStep!=level)configure(draftStep<level?'=':'-');
            expectWidth=width;expectedStep=level;
            configure('\n');
            CHECK(ready&&!tx&&channel.width==width&&channel.low==2430&&txStep==level&&driverStep==level);
            CHECK(good==0&&miss==0&&late==0&&!txOpen&&starts==stops);
            const int slots=width==40?53:27;
            clickG0();CHECK(tx&&!txOpen);
            banksBefore=readingBanks;
            sendAudio();
            CHECK(tx&&txOpen&&starts==stops+1&&readingBanks==banksBefore+3&&lastStreamSlots==slots);
            CHECK(good==0);
            clickG0();sendAudio();
            CHECK(ready&&!tx&&!txOpen&&starts==stops);
        }
    }
    // HOP: two 40 MHz halves, alternating about every 10 ms while TX stays on.
    chooseWidth(80);expectWidth=80;
    CHECK(pending().hops()&&selfTest(pending().carrier(1)));
    for(char c:"2702")configure(c);
    configure('\n');CHECK(editing&&!ready&&starts==stops);
    for(int i=0;i<4;i++)configure('<');
    for(char c:"2571")configure(c);
    rejectTune=2631;configure('\n');CHECK(editing&&!ready&&!tx);
    CHECK(sameText(status,"HOP B RX tune failed"));
    rejectTune=2591;configure('\n');CHECK(editing&&!ready&&!tx);
    CHECK(sameText(status,"RX tune failed"));
    rejectTune=0;configure('\n');
    CHECK(ready&&!editing&&lo==2591&&warmA==2591&&warmB==2631&&lpf==5);
    CHECK(channel.hops()&&driverStep==17&&rxSide==0);
    // HOP receiver picks the other half when the first is silent.
    good=played=0;rxSide=0;listen();slot=0;prev=-1;
    injectFrame(21,channel.carrier(1));
    muted=warmA;
    receiveAudio();CHECK(lo==warmA&&good==0);
    clockUs+=RxSearchUs;receiveAudio();
    CHECK(lo==warmB&&good==1&&played==1&&rxSide==1);
    muted=0;configure('u');expectWidth=80;configure('\n');
    CHECK(ready&&!tx&&rxSide==0);
    // HOP noise transmission alternates A/B after every chunk.
    int startBase=starts,stopBase=stops;
    clickG0();CHECK(tx&&!txOpen&&lo==warmA);
    sendAudio();
    CHECK(tx&&txOpen&&txSide==1&&lo==warmB&&rxSide==1);
    CHECK(starts==startBase+2&&stops==stopBase+1);
    sendAudio();
    CHECK(tx&&txOpen&&txSide==0&&lo==warmA&&rxSide==0);
    CHECK(starts==startBase+3&&stops==stopBase+2);
    clickG0();sendAudio();
    CHECK(ready&&!tx&&!txOpen&&txSide==0&&starts==stops&&starts==startBase+3);
    // A delayed failure must be distinguishable from a failed first start.
    clickG0();sendAudio();CHECK(txOpen);
    clockUs+=60000000;rangeBegin=true;sendAudio();rangeBegin=false;
    CHECK(editing&&!ready&&!tx&&!txOpen&&starts==stops);
    show();CHECK(sameText(screen.heading,"SET")&&sameText(screen.message,"TX interrupted"));
    CHECK(sameText(screen.hint,"TX blocked in SET. G0: acknowledge"));
    const int afterInterrupt=starts;
    clockUs+=60000000;stepPTT();clickG0();
    CHECK(editing&&!ready&&!tx&&!txOpen&&starts==afterInterrupt);
    CHECK(dirty);show();
    CHECK(sameText(screen.message,"TX interrupted")&&sameText(screen.hint,"Acknowledged. TX blocked in SET."));
    clickG0();CHECK(!dirty&&editing&&!ready&&!tx&&!txOpen&&starts==afterInterrupt);
    // Holding G0 across the fault cannot acknowledge it. Require a release and a fresh press.
    down=true;txStartFailed();clockUs+=G0DebounceUs+1;stepPTT();releaseG0();show();
    CHECK(sameText(screen.hint,"TX blocked in SET. G0: acknowledge"));
    clickG0();show();
    CHECK(sameText(screen.hint,"Acknowledged. TX blocked in SET."));
    CHECK(editing&&!ready&&!tx&&!txOpen&&starts==afterInterrupt);
    // A new press after returning to RX must have no stale history.
    configure('\n');clickG0();rangeBegin=true;sendAudio();rangeBegin=false;
    CHECK(editing&&!tx&&!txOpen&&starts==stops&&sameText(status,"TX start failed"));
    // Radio init selects the widest TX baseband LPF and weakest gain step.
    driverStep=17;
    const int gains=gainCalls;
    CHECK(initRadio());
    CHECK(txLpfA==0&&txLpfB==0&&driverStep==0&&gainCalls==gains+1);
    CHECK(orderOk);
    startupError("SDR init failed");
    CHECK(!editing&&!ready&&sameText(screen.heading,"ERR"));
    CHECK(sameText(screen.message,"SDR init failed"));
    return 0;
}
