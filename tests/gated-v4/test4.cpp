#include "../../code/PregSafe_GatedV4/PregSafe_GatedV4.ino"
#define EXPECT(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d ms=%u: %s\n",__LINE__,unsigned(millis()),#x); exit(1); } } while(0)
static float simulatedAngle=0;
static bool feed=true, noisy=false;
static int axis=0;
static unsigned notes=0, silentAt=0, onset[128], duration[128];
static unsigned readCount() {
  unsigned n=0;
  for (int p=4;p<=9;p++) n+=adcReads[p];
  return n;
}
static void run(unsigned n) {
  while (n--) {
    const uint32_t t=millis();
    const unsigned before = readCount();
    const int imuBefore=calls;
    const bool wasOn = outputs[21]==LOW;
    if (feed && (imuSession()&1u) && t%100==0) {
      ImuData in{};
      memcpy(in.id,TARGET_ID,13);
      in.angleDeg[axis]=simulatedAngle;
      imuPublish(in,imuSession());
    }
    if (noisy) adcIn[4]=((t/100)%2)?420:900;
    loop();
    EXPECT(millis()==t+1);
    EXPECT(closed == bool(imuSession()&1u));
    EXPECT(buzzing==(outputs[21]==LOW));
    if (!closed) {
      EXPECT(readCount()==before && calls==imuBefore && !sampled);
      EXPECT(!alarmState.ref.ready && alarmState.stage==0 && !peak && !imu.id[0]);
      EXPECT(!outputs[39] && !outputs[40] && !outputs[41]);
      EXPECT(!buzzing || chime.pending);
    }
    if (buzzing && !wasOn) {
      EXPECT(notes<128);
      onset[notes++]=t;
    }
    if (!buzzing && wasOn) {
      silentAt=t;
      EXPECT(notes>0);
      duration[notes-1]=t-onset[notes-1];
    }
  }
}
static void pressure(int x) {
  for (int i=4;i<=9;i++) adcIn[i]=x;
}
static void verifyPair(unsigned i,uint32_t start) {
  EXPECT(notes>=i+2);
  EXPECT(onset[i]==start+60 && onset[i+1]==start+210);
  EXPECT(duration[i]==40 && duration[i+1]==40);
}
static void edge(int newLevel) {
  const bool prior=closed;
  const unsigned i=notes;
  const uint32_t t=millis();
  inputs[10]=newLevel;
  run(40); EXPECT(closed==prior);
  run(1); EXPECT(closed!=prior && !buzzing);
  EXPECT(!alarmState.ref.ready);
  run(301); EXPECT(!chime.pending && notes==i+2 && !buzzing);
  verifyPair(i,t+40);
}
static void packetCheck() {
  EXPECT(findSensor(String(TARGET_ID))); // A second, unrelated WT55 network is visible.
  uint8_t *p = WiFiUDP::packet;
  memcpy(p,TARGET_ID,12);
  p[39]=0x40; // X=90 degrees
  p[52]=13; p[53]=10;
  WiFiUDP::packets=1;
  WiFi.connected=true;
  receiveSession(TARGET_ID,imuSession());
  EXPECT(WiFiUDP::dataPort==1399 && WiFiUDP::requestPort==9250);
  EXPECT(WiFiUDP::lastRequest=="WIT192.168.4.2\r\n");
  ImuData d;
  EXPECT(!strcmp(imuRead(d),"OK") && d.angleDeg[0]==90);
  p[11]^=1;
  WiFiUDP::packets=1;
  WiFi.connected=true;
  receiveSession(TARGET_ID,imuSession());
  EXPECT(!strcmp(imuRead(d),"BAD_FRAME") && !d.id[0]);
  puts("PASS exact AP selection, UDP request, 54-byte frame, rejection of wrong ID");
}
int previouslyPassing(int argc, char **argv) {
  bool bootClosed=argc>1 && !strcmp(argv[1],"closed");
  trace=argc>2;
  inputs[47]=HIGH;
  inputs[10]=bootClosed?HIGH:LOW;
  pressure(900);
  setup();
  EXPECT(closed==bootClosed);
  run(3000);
  EXPECT(notes==0 && !buzzing);
  if (bootClosed) {
    EXPECT(calls>0 && alarmState.ref.ready && outputs[39]);
    puts("PASS boot with HIGH: closed, no initial double chime, sampling and reference");
    packetCheck();
    return 0;
  }
  EXPECT(!readCount() && !calls);
  inputs[10]=HIGH; run(25); inputs[10]=LOW; run(60);
  for (const char *cmd="tgyrbcp m";*cmd;++cmd) { Serial.key=*cmd; run(50); }
  EXPECT(!readCount() && !calls && !notes);
  puts("PASS LOW idle, no ADC/IMU reads, no boot noise, debounce, manual outputs blocked");
  edge(HIGH); run(2400);
  EXPECT(outputs[39] && alarmState.ref.ready && !buzzing);
  for (int i=4;i<=9;i++) EXPECT(adcReads[i]>0 && adc[i-4]==900);
  const uint32_t old=imuSession();
  ImuData oldFrame=imu;
  edge(LOW);
  pressure(3700); run(2000);
  EXPECT(notes==4);
  puts("PASS both edges: 60 ms lead, 40/110/40 ms pair, no sampling while open");
  pressure(1300); edge(HIGH);
  const uint32_t pre=latest.count;
  imuPublish(oldFrame,old);
  EXPECT(latest.count==pre);
  run(2300);
  EXPECT(alarmState.ref.ready && alarmState.ref.adc[0]==1300 && outputs[39]);
  puts("PASS new reference on reclosure, stale session frame blocked");
  simulatedAngle=16; run(550);
  EXPECT(alarmState.stage==1 && outputs[40]);
  simulatedAngle=32; run(800);
  EXPECT(alarmState.stage==2 && outputs[41] && buzzing);
  edge(LOW);
  EXPECT(!closed);
  puts("PASS IMU warning and continuous alarm interrupted by opening, then two notes");
  simulatedAngle=0; pressure(900);
  edge(HIGH); run(2500);
  adcIn[8]=3200; run(800);
  EXPECT(alarmState.stage==2 && outputs[41] && buzzing && alarmState.channel==5);
  edge(LOW);
  puts("PASS FSR5 relative alarm interrupted by opening, then two notes");
  pressure(850);
  const unsigned i=notes;
  const uint32_t t=millis();
  inputs[10]=HIGH; run(100); inputs[10]=LOW; run(550);
  EXPECT(notes==i+4 && !closed);
  verifyPair(i,t+40); verifyPair(i+2,t+340);
  puts("PASS queued close/open produces four notes with immediate gate change");
  edge(HIGH); run(2300);
  feed=false; run(1200);
  EXPECT(closed && !alarmState.online && !buzzing && !outputs[39]);
  pressure(3000); run(800);
  EXPECT(buzzing && outputs[41]);
  edge(LOW);
  puts("PASS IMU timeout, pressure fallback and opening");
  return 0;
}

static void init(int adc=0) {
  inputs[47]=HIGH;
  inputs[10]=HIGH;
  pressure(adc);
  setup();
}


static void startHold(){
  inputs[47]=LOW;
  run(3030); EXPECT(!calibration.active);
  run(30); EXPECT(calibration.active && !buzzing);
  inputs[47]=HIGH;
}
static void calibrate(){
  startHold();
  run(1200); EXPECT(!calibration.active && calibration.result);
}
extern "C" int simulate(int n) {
  if(n==0 || n==1){
    char a[]="closed"; char *argv[]={a,a};
    return previouslyPassing(n?2:1,argv);
  }
  init();
  if(n==2){
    adcIn[4]=3190; run(3000);
    EXPECT(alarmState.stage==0 && !buzzing && !alarmState.isolate1 && alarmState.ref.suspect1);
    simulatedAngle=42;
    startHold();
    for(int i=0;i<12;i++){ adcIn[4]=i%2?3180:3200; run(100); }
    EXPECT(alarmState.isolate1 && !buzzing && alarmState.stage==0);
    EXPECT(alarmState.ref.adc[0]>=3180 && alarmState.ref.adc[0]<=3200 && alarmState.pose.angles[0]==42);
    EXPECT(adc[0]==3180 && !outputs[39]);
    bool red=outputs[41]; run(350); EXPECT(red!=outputs[41] && !buzzing);
    simulatedAngle=58; run(600); EXPECT(alarmState.stage==1 && lit==YELLOW_LED);
    simulatedAngle=79; run(850); EXPECT(alarmState.stage==2 && buzzing && lit==RED_LED);
    simulatedAngle=42; run(1000); EXPECT(!buzzing && !alarmState.stage);
    for(int p=5;p<=9;p++){
      adcIn[p]=2900; run(850);
      EXPECT(alarmState.stage==2 && buzzing && alarmState.channel==p-3);
      adcIn[p]=0; run(950); EXPECT(!buzzing && alarmState.stage==0);
    }
    edge(LOW); EXPECT(!alarmState.isolate1);
    edge(HIGH); run(900); EXPECT(!alarmState.isolate1 && !buzzing && alarmState.stage==0);
    puts("PASS 3180-3200, isolate only on manual hold, red blink, motion and all five pressure alarms, reopen");
  }else if(n==3){
    run(2000); simulatedAngle=66; run(1000); EXPECT(buzzing);
    calibrate(); EXPECT(!alarmState.isolate1 && !buzzing && alarmState.pose.angles[0]==66);
    EXPECT(alarmState.ref.ready && lit==GREEN_LED);
    run(1800); EXPECT(lit==GREEN_LED && !buzzing);
    pressure(850); run(1000); EXPECT(buzzing);
    simulatedAngle=-122; calibrate();
    for(int i=0;i<6;i++) EXPECT(alarmState.ref.adc[i]==850);
    EXPECT(!buzzing && alarmState.pose.angles[0]==-122);
    pressure(0); run(1000); EXPECT(buzzing && alarmState.channel>0);
    puts("PASS manual all-zero tare, new pose, replace six active references, subsequent contact loss");
  }else if(n==4){
    adcIn[4]=3200; adcIn[5]=50; run(1100); calibrate();
    run(700); EXPECT(!alarmState.isolate1 && !buzzing);
    adcIn[5]=0; calibrate(); EXPECT(alarmState.isolate1 && !buzzing);
    adcIn[4]=0; Serial.key='c';run(1300);
    EXPECT(!alarmState.isolate1 && !buzzing && lit==GREEN_LED);
    adcIn[4]=3000;run(850);EXPECT(buzzing && alarmState.channel==1);
    puts("PASS reject isolation when another FSR is >=50; c after repair restores FSR1");
  }else if(n==5){
    run(2000); simulatedAngle=35; run(900); EXPECT(buzzing);
    startHold(); run(500);simulatedAngle=60;run(900);
    EXPECT(!calibration.active && buzzing && alarmState.pose.angles[0]==0);
    feed=false; run(1200); calibrate();
    EXPECT(!alarmState.online && alarmState.pose.angles[0]==0 && lit!=GREEN_LED);
    feed=true;run(1100);EXPECT(buzzing);
    startHold();edge(LOW);EXPECT(!calibration.active && !buzzing);
    puts("PASS motion and missing IMU reject calibration; opening during capture cancels");
  }else if(n==6){
    run(2100); simulatedAngle=35;run(900); EXPECT(buzzing);
    startHold(); adcIn[4]=2800;run(200);adcIn[4]=0;run(1050);
    EXPECT(buzzing && !alarmState.isolate1 && alarmState.ref.adc[0]==0);
    puts("PASS reject unstable calibration");
  }else if(n==7 || n==8 || n==9){
    run(2500);
    if(n==8) edge(LOW);
    if(n==9){ simulatedAngle=40; run(1200); EXPECT(buzzing); }
    inputs[47]=LOW; run(120); inputs[47]=HIGH;run(40); loop();
    EXPECT(poweredOff && !buzzing && !closed && !outputs[39] && !outputs[40] && !outputs[41]);
    EXPECT(outputs[21]==HIGH && !(imuSession()&1u) && wifiStopped && wakeDisabled && sleepCalled && holdOutputs);
    unsigned before=readCount(), beforeIMU=calls, prior=notes;
    for(int i=0;i<100;i++){
      inputs[10]=i%2; inputs[47]=(i/4)%2; Serial.key='c'; loop();
      EXPECT(poweredOff && !buzzing && !outputs[39] && !outputs[40] && !outputs[41]);
      EXPECT(before==readCount() && calls==beforeIMU && notes==prior);
    }
    puts("PASS power-off latch ignores reed, button, serial; all ADC and IMU reads stop");
  }else if(n==10){
    pressure(3100);run(3000);
    EXPECT(alarmState.ref.ready && !alarmState.ref.suspect1 && !buzzing && lit==GREEN_LED);
    adcIn[5]=2200;run(600);EXPECT(lit==YELLOW_LED && alarmState.channel==2);
    adcIn[5]=800;run(1050);EXPECT(buzzing && lit==RED_LED);
    puts("PASS high stable baseline does not trigger pressure; relative change triggers yellow and red");
  }else if(n==11){
    noisy=true;run(3000);
    EXPECT(!alarmState.ref.valid[0] && alarmState.ref.valid[1] && !buzzing);
    adcIn[5]=750;run(1000);EXPECT(buzzing && lit==RED_LED && alarmState.channel==2);
    puts("PASS independent references when one channel is noisy");
  }else return 3;
  return 0;
}
