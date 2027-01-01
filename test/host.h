#pragma once
#include "Arduino.h"
#include <PubSubClient.h>
constexpr int INPUT=0,OUTPUT=1,HIGH=1,LOW=0,WL_CONNECTED=3,WIFI_STA=1,WIFI_AP_STA=3,HTTP_GET=1,HTTP_POST=2;
struct Ticker {
  Action callback;
  void attach_ms(int,Action cb){callback=cb;}
  void detach(){callback=nullptr;}
};
struct {
  byte mem[512]{};
  void begin(int){}
  template<class T>void get(int addr,T& t){memcpy(&t,mem+addr,sizeof t);}
  template<class T>void put(int addr,const T& t){memcpy(mem+addr,&t,sizeof t);}
  void commit(){}
} EEPROM;
struct {
  unsigned baud=0;
  Bytes last;
  unsigned tx=0;
  std::deque<byte> input;
  void setRxBufferSize(int){}
  void begin(int b){baud=b;}
  void end(){}
  bool available(){return !input.empty();}
  int read(){int b=input.front();input.pop_front();return b;}
  void write(const byte*p,size_t n){
    assert(n>=4 && n==unsigned(p[1])+3);
    byte x=0;for(unsigned i=0;i<n;i++)x^=p[i];assert(!x);
    ++tx;
    last.assign(p,p+n);
  }
} Serial;
struct {
  bool online=false;
  void persistent(bool){}
  void mode(int){}
  int status(){return online?WL_CONNECTED:0;}
  void hostname(const char*){}
  void softAP(const char*){}
  void softAPdisconnect(bool){}
  void disconnect(){online=false;}
  void begin(const char*,const char*){}
  void macAddress(byte *p){for(unsigned i=0;i<6;i++)p[i]=i+1;}
  IPAddress localIP(){return {};}
  int RSSI(){return -61;}
} WiFi;
struct {
  bool restarted=false;
  unsigned getChipId(){return 0x112233;}
  struct Reset { unsigned reason=4; } reset;
  Reset* getResetInfoPtr(){return &reset;}
  unsigned getFreeHeap(){return 32768;}
  void restart(){restarted=true;}
} ESP;
struct OTA {
  Action start;
  bool running=false;
  void onStart(Action cb){start=cb;}
  bool isRunning(){return running;}
  void begin(){}
  void handle(){}
  void setPassword(const char*){}
  void setHostname(const char*){}
} ArduinoOTA, Update;
struct ESP8266WebServer {
  unsigned clientTimeout=0;
  ESP8266WebServer& client(){return *this;}
  void setTimeout(unsigned ms){clientTimeout=ms;}
  std::map<std::pair<String,int>,Action> routes;
  std::map<String,String> args;
  String response;
  bool admin=true;
  bool authenticate(const char*,const char*){return admin;}
  void requestAuthentication(){code=401;}
  int code=0;
  ESP8266WebServer(int){}
  void on(String route,int type,Action fn){routes[{route,type}]=fn;}
  void send(int status,const char*,String body){code=status;response=body;}
  bool hasArg(String k){return args.count(k);}
  String arg(String k){return hasArg(k)?args.at(k):String();}
  void begin(){}
  void handleClient(){}
  int call(String path,int type=HTTP_GET,std::map<String,String> fields={}){
    args=fields;code=0;response.clear();routes.at({path,type})();return code;
  }
};
struct ESP8266HTTPUpdateServer {template<class... T>void setup(T...){}};

// GPIO bus model. The firmware still clocks each bit and verifies registers.
// Baselines equal zero after offset conversion; channel ADC gives exactly 500 ohm.
struct {
  int level[17]{},mode[17]{};
  uint8_t reg[128]{};
  int written=0,readBits=0;
  unsigned word=0;
  bool fault=false;
  unsigned channels=0;
  void write(int pin,int v){
    level[pin]=v;
    if(pin==16 && !v){word=written=readBits=0;}
    if(pin==14 && v && !level[16] && mode[12]==OUTPUT) {
      word=(word<<1)|level[12];
      if(++written==16){
        int addr=(word>>8)&127;
        reg[addr]=word&255;
        if(addr==7 && reg[addr])++channels;
      }
    }
  }
  int read(){
    assert(mode[12]==INPUT && written==8 && word<128);
    if(fault)return 0;
    unsigned v=word==10?64:reg[word];
    int width=8;
    if(word==9){v=reg[7]?500*512:0x800000; width=24;}
    assert(readBits<width);
    return (v>>(width-1-readBits++))&1;
  }
} bus;
inline void pinMode(int pin,int dir){bus.mode[pin]=dir;}
inline void digitalWrite(int pin,int v){bus.write(pin,v);}
inline int digitalRead(int pin){assert(pin==12);return bus.read();}
