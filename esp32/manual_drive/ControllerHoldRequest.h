#ifndef ACAR_CONTROLLER_HOLD_REQUEST_H
#define ACAR_CONTROLLER_HOLD_REQUEST_H
#include <stdint.h>
class ControllerHoldRequest {
 public:
  enum Action { NONE, BEGIN, FIRE };
  Action Poll(bool down,bool safe,uint32_t now,uint32_t duration){
    if(!safe){Reset();return NONE;}
    if(!down){released_=true;holding_=sent_=false;return NONE;}
    if(!released_)return NONE;
    if(!holding_){holding_=true;since_=now;return BEGIN;}
    if(!sent_&&now-since_>=duration){sent_=true;return FIRE;}
    return NONE;
  }
  void Reset(){released_=holding_=sent_=false;}
  uint8_t State()const{return sent_?3U:holding_?2U:released_?1U:0U;}
 private:
  bool released_=false,holding_=false,sent_=false;uint32_t since_=0;
};
#endif
