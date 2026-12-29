#pragma once
constexpr int ESP_SLEEP_WAKEUP_ALL=0;
static bool sleepCalled=false,wakeDisabled=false;
void esp_sleep_disable_wakeup_source(int s){wakeDisabled=(s==ESP_SLEEP_WAKEUP_ALL);}
void esp_deep_sleep_start(){ sleepCalled=true; }
