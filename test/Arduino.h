#pragma once
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <deque>
#include <vector>
#include <string>
#include <type_traits>
#include <algorithm>
using byte=uint8_t;
using boolean=bool;
using Bytes=std::vector<byte>;
using Action=std::function<void()>;
#define F(x) (x)
#define pgm_read_byte_near(p) (*(p))
constexpr int HEX=16;
struct String: std::string {
  using std::string::string;
  String(const std::string& s):std::string(s){}
  template<typename T, typename=std::enable_if_t<std::is_integral_v<T>>>
  explicit String(T val,int base=10) {
    char buf[64];
    snprintf(buf,sizeof(buf),base==16?"%x":"%d",int(val));
    assign(buf);
  }
  String(float v,int digits){char b[64];snprintf(b,sizeof(b),"%.*f",digits,v);assign(b);}
  void remove(size_t pos){erase(pos);}
  void trim(){erase(0,find_first_not_of(" \t\r\n"));erase(find_last_not_of(" \t\r\n")+1);}
  int toInt()const{return atoi(c_str());}
  float toFloat()const{return strtof(c_str(),nullptr);}
};
inline uint32_t clockMs=0;
inline uint32_t millis(){return clockMs;}
inline Action duringDelay;
inline void delay(unsigned ms){clockMs+=ms;if(duringDelay)duringDelay();}
inline void delayMicroseconds(unsigned){}
inline void yield(){}
struct Print {virtual size_t write(uint8_t){return 1;}};
struct Stream:Print {};
struct IPAddress {
  IPAddress(int=0,int=0,int=0,int=0){}
  String toString()const{return "192.0.2.1";}
};
struct Client:Stream {
  bool open=false;
  std::deque<byte> input;
  std::map<String,String> retained;
  String will;
  int connect(const char*,int){open=true;return 1;}
  int connect(IPAddress,int){open=true;return 1;}
  void stop(){open=false;input.clear();}
  void flush(){}
  bool connected(){return open;}
  unsigned available(){return input.size();}
  virtual int read(){
    if(input.empty())return -1;
    int v=input.front();input.pop_front();return v;
  }
  using Stream::write;
  size_t write(const uint8_t *buf,size_t n) {
    if(!open)return 0;
    if(buf[0]==0x10) {
      will=std::string((const char*)buf,n);
      input.insert(input.end(),{0x20,2,0,0});
    } else if(buf[0]==0xc0) input.insert(input.end(),{0xd0,0});
    else if(buf[0]==0x31){
      size_t i=1;
      while(i<n && (buf[i++] & 0x80)){}
      assert(i+2<=n);
      unsigned len=buf[i]*256+buf[i+1];
      i+=2;
      assert(i+len<=n);
      retained[String((const char*)buf+i,len)]=String((const char*)buf+i+len,n-i-len);
    }
    return n;
  }
  void setTimeout(int){}
};
using WiFiClient=Client;using std::isfinite;
