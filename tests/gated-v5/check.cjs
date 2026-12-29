function shutdownBoard() {
  poweredOff=true;
  closed=false;
  imuSetActive(false);
  calibration.active=false;
  chime.pending=0;
  buzzing=false;
  lit=DARK;
  digitalWrite(BUZZ,BUZZ_OFF);
  for (const pin of LEDS) digitalWrite(pin,LOW);
  Serial.println("已停测｜再按一次同一按钮开机");
  stopRadio=true;
  const start=millis();
  while (!radioStopped && millis()-start<2000 && digitalRead(BUTTON)==HIGH) delay(10);
  // 未能安全停下网络任务或不能睡眠时，仍保留按键轮询，避免装盒后无法恢复。
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  let canSleep=radioStopped && gpio_wakeup_enable(BUTTON,GPIO_INTR_LOW_LEVEL)==ESP_OK
                && esp_sleep_enable_gpio_wakeup()==ESP_OK;
  if (canSleep) {
    gpio_hold_en(BUZZ);
    for (const pin of LEDS) gpio_hold_en(pin);
  }
  for (;;) {
    if (digitalRead(BUTTON)==LOW) {
      delay(DEBOUNCE_MS);
      if (digitalRead(BUTTON)==LOW) {
        // 等开机按键松开且稳定，不把这次按键送给开机后的关机或校准逻辑。
        let released=millis();
        while (millis()-released<DEBOUNCE_MS) {
          if (digitalRead(BUTTON)==LOW) released=millis();
          delay(5);
        }
        gpio_wakeup_disable(BUTTON);
        esp_restart();
      }
    } else if (canSleep) {
      // 定时检查只用于兜底，不能启动采样或声光。
      esp_sleep_enable_timer_wakeup(150000);
      if (esp_light_sleep_start()!=ESP_OK) canSleep=false;
    } else delay(10);
  }
}

function handleInputs(now) {
  if (button.update(now)) {
    if (button.level==LOW) {
      pressedAt=now;
      held=false;
      reportNow=true;
    } else if (!held) {
      if (now-pressedAt < HOLD_MS) { shutdownBoard(); return; }
      if (closed) beginCalibration(now);
    }
  }
  if (reed.update(now)) setGate(reed.level == REED_CLOSED_LEVEL,now,true);
  if (button.level==LOW && !held && now-pressedAt>=HOLD_MS) {
    held=true;
    if (closed) beginCalibration(now);
  }
}
const LOW=0,HIGH=1,DEBOUNCE_MS=40,HOLD_MS=3000,LEDS=[39,40,41],BUZZ=21,BUZZ_OFF=1,BUTTON=47,DARK=3,ESP_SLEEP_WAKEUP_ALL=0,ESP_OK=0,GPIO_INTR_LOW_LEVEL=0;
let button={level:1,update:()=>true},reed={update:()=>false},t,pressedAt,held,closed,poweredOff,calibration={},chime={},buzzing,lit,stopRadio,radioStopped,reportNow,failSleep,cal,until;
let Serial={println:()=>{}};
function digitalRead(p){if(p!==47)throw Error('unexpected read'); return t>=1000&&t<until||t>=300&&t<310?0:1}
function delay(x){t+=x;if(t>9000)throw Error('timeout')}
function millis(){return t}
function esp_restart(){throw 'restart'}
function imuSetActive(b){if(b)throw Error('sensor')}
function digitalWrite(p,v){if(v!==Number(p===21))throw Error('output')}
function gpio_hold_en(){} function gpio_wakeup_disable(){} function esp_sleep_enable_timer_wakeup(){}
function gpio_wakeup_enable(){return 0} function esp_sleep_enable_gpio_wakeup(){return 0}
function esp_sleep_disable_wakeup_source(){}
function esp_light_sleep_start(){if(failSleep)return 1;delay(10);return 0}
function beginCalibration(){cal++}
for(const active of [true,false])for(const ready of [true,false])for(const fail of [true,false])for(const end of [1150,4700]){
 t=0; closed=active; poweredOff=false; cal=0; radioStopped=ready; failSleep=fail; until=end;
 button.level=LOW;handleInputs(t); t=150;button.level=HIGH;
 try{handleInputs(t);throw Error('no sleep')}catch(e){if(e!=='restart')throw e}
 if(t<end+35||cal||!poweredOff||closed||!stopRadio)throw Error('bad wake');
}
t=0;closed=true;poweredOff=false;button.level=LOW;handleInputs(t);button.update=()=>false;handleInputs(3100);button.update=()=>true;button.level=HIGH;handleInputs(3200);
if(cal!==1||poweredOff)throw Error('hold');
console.log('PASS 16 simulated button cycles + calibration');
