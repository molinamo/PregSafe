#pragma once
using gpio_num_t=int;
static bool holdOutputs=false;
void gpio_hold_en(int){}
void gpio_hold_dis(int){}
void gpio_deep_sleep_hold_en(){holdOutputs=true;}
void gpio_deep_sleep_hold_dis(){holdOutputs=false;}
