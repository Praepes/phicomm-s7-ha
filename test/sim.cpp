#define S7_HOST 1
#include "../src/main.cpp"
#include <fstream>
#include <random>
#include <iostream>

static Bytes frame(unsigned weight=0,byte flags=128) {
  Bytes f(21);
  f[0]=0xc5; f[1]=18; f[2]=16;
  f[3]=byte(weight>>8); f[4]=byte(weight); f[14]=flags;
  f.back()=s7::checksum(f.data(),20);
  return f;
}
static void inject(Bytes f){Serial.input.insert(Serial.input.end(),f.begin(),f.end());}
static void tick(unsigned ms,unsigned weight=0,byte flags=128){
  delay(ms);inject(frame(weight,flags));loop();
}
static void qualify(){for(int i=0;i<4;i++)tick(500);}
static void command(String key,String msg,byte header=0x30) {
  String t=topicBase()+"/cmd/"+key;
  Bytes b={header,byte(t.size()+msg.size()+2),0,byte(t.size())};
  b.insert(b.end(),t.begin(),t.end());b.insert(b.end(),msg.begin(),msg.end());
  auto &q=wifiClient.input;q.insert(q.end(),b.begin(),b.end());
  loop();
}
static void checkFrames(){
  for(unsigned n=0;n<256;n++){
    byte f[7];
    s7::status(f,n,n&8);
    assert(!s7::checksum(f,7) && f[0]==0xc6 && !f[5] && f[3]==(n&31));
    assert(f[4]==!!(n&8));
  }
  s7::Decoder p;
  unsigned hits=0;
  auto valid=[&](const byte *d,byte len){
    assert(len<=40&&len==d[1]+3&&!s7::checksum(d,len));
    ++hits;
  };
  for(auto b:Bytes{0xc5,0xff,0xc5,0,0xc6,35})p.feed(b,0,valid);
  for(auto b:frame())p.feed(b,1,valid);
  p.expire(200,valid);
  assert(hits==1);
  auto f=frame();
  for(unsigned i=0;i<f.size();++i){
    auto broken=f;broken[i]^=1;
    for(byte b:broken)p.feed(b,300,valid);
    p.expire(500,valid);
  }
  assert(hits==1);
  std::mt19937 rng(132);
  for(int i=0;i<1000000;i++)p.feed(byte(rng()),600+i/12,valid);
  p.expire(90000,valid);
  unsigned saved=hits;
  for(auto b:f)p.feed(b,90001,valid);
  assert(hits==saved+1);
  s7::MqttHeader h;
  for(byte b:Bytes{0x31,0x81,1})h.push(b);
  for(int i=0;i<129;i++)h.push(i);
  assert(!h.freshPublish());
  h.push(0x30);h.push(0);assert(h.freshPublish());
  std::cout<<"PASS status bits, XOR, malformed and fragmented frames, 1M random bytes\n";
}
int main(){
  checkFrames();
  setup();
  assert(!opt.hold && cfg.heaterPin==-1 && !bus.level[13]);
  assert(!requestHeat(true,false));
  cfg.heaterPin=15;cfg.weightDiv=NAN;cfg.age=255;validateConfig();
  assert(cfg.heaterPin==-1 && cfg.age==25 && cfg.weightDiv==100);
  cpStr(cfg.ssid,33,"a'b");
  cpStr(cfg.mqttHost,65,"broker");
  cpStr(cfg.pass,65,"secret-wifi");
  cpStr(cfg.otaPass,33,"secret-ota");
  cpStr(cfg.mqttPass,65,"secret-mqtt");
  EEPROM.put(0,cfg);
  Options old={0x53374f32,1,128,{2,3,4,1,1},1};
  EEPROM.put(384,old);
  loadConfig();
  assert(!opt.hold && !opt.resync && !opt.powerMask && cfg.ssid[1]==39);
  WiFi.online=true;
  delay(5500);loop();
  assert(mqtt.connected() && wifiClient.will.find("offline")!=String::npos);
  assert(!m.mcuAlive && !linkState.probes && !Serial.tx);
  command("keep_awake","ON");
  for(int i=0;i<90;++i){delay(1000);serviceLink();}
  assert(!Serial.tx && !linkState.probes);
  assert(web.call("/panel",HTTP_POST,{{"test","2"}})==409);
  command("keep_awake","OFF");
  // Actual empty S7 platform captured before the first OTA.
  const Bytes real={0xc5,0x12,0x10,0,0,1,0x9e,0x16,4,0x16,0x12,0x49,0x20,6,0x84,0,4,0,3,4,0xa6};
  for(auto b:real){inject({b});serviceLink();}
  assert(uartBytes==21 && uartFrames==1 && uartTx==1 && lastCommand==0xc510);
  assert(Serial.last==Bytes({0xc6,4,16,0,0,0,0xd2}));
  assert(m.mcuAlive && !personOnScale && !heatAllowed() && linkState.flags==0x84);
  assert(web.call("/hold",HTTP_POST,{{"on","1"}})==200 && opt.hold);
  assert(web.call("/hold",HTTP_POST,{{"on","0"}})==200 && !opt.hold);
  assert(mqtt.connected() && linkState.received==1 && !wifiReconnectPending);
  delay(5100);serviceLink();assert(!m.mcuAlive && Serial.tx==1);
  std::cout<<"PASS v1.0 real frame replay, no TX on silent start, opt-in migration\n";
  loop();
  assert(web.call("/")==200 && web.response.find("secret-")==String::npos);
  assert(web.response.find("a&#39;b")!=String::npos);
  std::ofstream(".pio/ui.html")<<web.response;
  std::ofstream configs(".pio/entities.jsonl");
  unsigned entities=0;
  for(const auto &v:wifiClient.retained)if(v.first.find("homeassistant/")==0){
    configs<<v.second<<"\n";++entities;
  }
  assert(entities==23);
  assert(!wifiClient.retained.count(topicBase()+"/state"));
  web.admin=false;
  assert(web.call("/panel",HTTP_POST,{{"reset","1"}})==401);
  assert(web.call("/save",HTTP_POST,{{"hp","13"}})==401);
  web.admin=true;
  assert(web.call("/panel",HTTP_POST,{{"i","5"},{"m","2"}})==400);
  for(int i=0;i<5;++i) {
    for(int j=0;j<8;++j){
      tick(100);
      assert(web.call("/panel",HTTP_POST,{{"i",String(i)},{"m",String(j)}})==200);
      assert(opt.led[i]==j && !(sentS0&0xe0) && sentS1==0);
      if(j==1||j==5||j==6)assert(!(sentS0&(1<<i)));
      if(j==2||j==4||j==7)assert(sentS0&(1<<i));
    }
    command(String("led")+String(i),"置位");
    loadConfig();assert(opt.led[i]==2);
    assert(web.call("/panel",HTTP_POST,{{"test",String(i)}})==200);
    uint8_t start=sentS0;
    delay(500);serviceLink();assert((start^sentS0)==(1<<i));
    tick(3000);tick(2500);assert(preview==-1 && (sentS0&(1<<i)));
  }
  assert(web.call("/panel",HTTP_POST,{{"reset","1"}})==200);
  loadConfig();for(byte mode:opt.led)assert(!mode);
  std::cout<<"PASS 40 panel settings, five MQTT selectors, preview expiry, auth, EEPROM and factory-bit isolation\n";
  command("age","39");command("height","180");command("sex","female");
  assert(cfg.age==39 && cfg.heightM==1.8f && !cfg.male);
  command("keep_awake","OFF");assert(!opt.hold);
  unsigned sent=Serial.tx;delay(1500);loop();assert(Serial.tx==sent);
  command("keep_awake","ON");assert(opt.hold);
  auto ackRx=linkState.received, ackTx=uartTx;
  inject({0xc5,1,0x12,0xd5});loop();assert(uartTx==ackTx);
  inject({0xc5,1,0x12,0xd6});loop();assert(Serial.last==Bytes({0xc6,1,0x12,0xd5}));
  assert(uartTx==ackTx+1 && linkState.received==ackRx && !heaterOn);
  std::cout<<"PASS stock 0x12 ACK, rejected corrupt request, no false weight or heat\n";
  inject({0xc5,1,0x13,0xd7});loop();assert(Serial.last==Bytes({0xc6,7,19,1,2,3,4,5,6,0xd5}));
  tick(10);assert(m.mcuAlive);
  auto received=linkState.received;
  assert(web.call("/unit",HTTP_POST,{{"v","1"}})==202 && Serial.last[2]==0xa1);
  inject({0xc6,1,0xa1,0x66});loop();assert(unitAckCount==1 && linkState.received==received);
  std::cout<<"PASS config migration, HA discovery, actual PubSubClient, profiles, panel, unit ACK\n";

  tick(100,7025);delay(3500);loop();assert(!m.csInitAttempts);
  tick(100,7080);assert(!m.csInitAttempts);
  tick(1000,7080);tick(1000,7080);
  unsigned before=linkState.received;
  uint32_t next=millis()+1100;
  duringDelay=[&]{if(millis()>=next){inject(frame(7080));next=millis()+200;}};
  tick(1000,7080);
  duringDelay=nullptr;
  assert(m.csOk && m.bodyValid && measurementDone && m.bodyRes==500);
  assert(bus.channels==9 && linkState.received>before+5);
  assert(fabsf(finalWeight-70.8f)<.01f && m.fatPct>5 && m.fatPct<75);
  assert(adcToOhm(1500,1000,500,8600)==500);
  tick(500);assert(!personOnScale && finalWeight>70);
  assert(web.call("/api/state")==200);std::ofstream(".pio/state.json")<<web.response;
  assert(web.clientTimeout==250 && lastControl==0xc6a1);
  assert(wifiClient.retained[topicBase()+"/state"].find("70.80")!=String::npos);
  tick(500,7000);
  bus.fault=true;
  assert(web.call("/impedance",HTTP_POST)==409 && !m.csOk && !m.bodyValid && !m.fatPct);
  bus.fault=false;
  next=millis()+300;
  duringDelay=[&]{if(millis()>=next){inject(frame());next+=10000;}};
  assert(!scanNow() && !personOnScale && !m.bodyValid);
  duringDelay=nullptr;
  std::cout<<"PASS 9-channel bit-bang, both ADC conversions, debounce, UART during scan, failure and step-off\n";

  assert(web.call("/save",HTTP_POST,{{"hp","13"},{"power","128"},{"hmax","3"},{"pass",""}})==200);
  assert(opt.powerMask==128 && !strcmp(cfg.pass,"secret-wifi"));
  delay(5500);loop();assert(mqtt.connected());
  tick(30);assert(!heatAllowed());
  qualify();
  command("heater","ON",0x31);assert(!heaterOn);
  command("heater","ON",0x38);assert(!heaterOn);
  command("heater","ON");assert(heaterOn && bus.level[13]);
  tick(500);assert(Serial.last[4]==1);
  for(int i=0;i<4;i++){tick(500);command("heater","ON");}
  tick(500);assert(!heaterOn && !bus.level[13]);
  auto on=[](){qualify();assert(web.call("/heater",HTTP_POST,{{"on","1"}})==200 && heaterOn);};
  on();tick(50,0,0);assert(!heaterOn);
  on();tick(50,0,0x88);assert(!heaterOn);
  on();tick(50,6000);assert(!heaterOn);
  on();delay(2100);heatTimer.callback();assert(!bus.level[13]);loop();
  on();Update.start();assert(!heaterOn);
  on();ArduinoOTA.start();assert(!heaterOn);
  on();WiFi.online=false;loop();assert(!heaterOn);WiFi.online=true;
  qualify();command("heater","ON");assert(heaterOn);wifiClient.stop();loop();assert(!heaterOn);
  delay(5100);loop();assert(!m.mcuAlive && mqtt.connected() && !heaterOn);
  on();clockMs=0xfffffff0;loop();assert(!heaterOn);
  clockMs=0xfffff7b0;on();assert(clockMs>0xffffff00);
  tick(1500);tick(1500);assert(!heaterOn);
  std::cout<<"PASS thermal interlocks, duplicate ON, MQTT replay, timer, OTA, WiFi, broker loss\n";

  opt.hold=1;
  uint32_t probes=linkState.probes;
  // Two possible slave policies. These are hypotheses, not captured firmware.
  // Only the first accepts status as activity. The second ignores it.
  uint32_t slaveIdle=0, lastReceived=linkState.received;
  for(int i=0;i<86400;i++){
    unsigned tx=Serial.tx; delay(1000);serviceLink();slaveIdle+=1000;
    if(Serial.tx>tx && Serial.last[2]==16 && !(Serial.last[3]&32)) slaveIdle=0;
    assert(slaveIdle<30000);
    if(i%2 && slaveIdle<30000){inject(frame());serviceLink();}
  }
  assert(linkState.received-lastReceived==43200 && linkState.probes-probes==86400 && m.mcuAlive && !heaterOn);
  unsigned losses=linkState.losses;
  for(int i=0;i<120;i++){delay(1000);serviceLink();inject(Serial.last);serviceLink();}
  assert(!m.mcuAlive && linkState.losses==losses+1 && !requestHeat(true,false));
  auto stopped=Serial.tx;
  delay(10000);serviceLink();assert(stopped==Serial.tx);
  tick(1);assert(m.mcuAlive);
  opt.resync=1;
  tick(200,0,0x90);
  delay(3000);serviceLink();
  assert(recoveryCount==1 && unitPending && Serial.last[2]==0xa1 && Serial.last[3]==1);
  inject({0xc6,1,0xa1,0x66});serviceLink();
  assert(unitAckCount==2);
  delay(2100);serviceLink();assert(!m.mcuAlive);
  tick(100);delay(3200);serviceLink();assert(recoveryCount==1);
  // Approximate the observed 880-sample burst using synthetic data, not
  // personal measurements. No empty report before silent timeout.
  opt.resync=0;
  delay(5100); serviceLink();
  unsigned beforeBurst=uartTx, sentProbes=linkState.probes;
  for (unsigned i=0;i<880;++i) {
    delay(74); inject(frame(4500,i<50?0x86:0x84)); serviceLink();
  }
  assert(linkState.lastRx-linkState.since==879*74 && personOnScale);
  for (int i=0;i<4;++i) { delay(1000); serviceLink(); }
  delay(1000);
  assert(!mcuSendStatus10());  // expired between scheduling and writing
  serviceLink();
  assert(uartTx-beforeBurst==884 && linkState.probes-sentProbes==4);
  assert(!personOnScale && !m.mcuAlive && linkState.emptyFrames==0);
  inject(frame()); serviceLink();
  assert(!linkState.seenLoad && linkState.emptyFrames==0);
  inject(frame(4500)); serviceLink();
  delay(80); inject(frame()); serviceLink();
  delay(1300); inject(frame()); serviceLink();
  delay(5100); serviceLink();
  assert(!m.mcuAlive && linkState.emptyFrames==2);
  assert(stateJson().find("\"empty_ms\":1300")!=String::npos);
  std::cout<<"PASS 880-sample burst, timeout boundary, and confirmed empty reports after load\n";
  auto arm=[](String v){return web.call("/trial",HTTP_POST,{{"mode",v}});};
  assert(arm("FF")==400);
  web.admin=false; assert(arm("14")==401);web.admin=true;
  for(auto v:{"14","1C","3C","34"}){
    auto tx=uartTx;
    assert(arm(v)==200 && uartTx==tx);
    for(int k=0;k<1000;k++){
      delay(72);inject(frame(0,0xc4));serviceLink();
      assert(Serial.last[3]==strtol(v,nullptr,16) && !Serial.last[4] && !Serial.last[5]);
    }
    assert(!heatAllowed() && !heaterOn && arm("14")==409);
    delay(5001);serviceLink();assert(!profile && !m.mcuAlive);
  }
  assert(arm("stock")==200);
  inject(frame(0,0xc4));serviceLink();assert(sentS0==0x34);
  inject({0xc5,1,18,0xd6});inject(frame(0,0xc4));serviceLink();assert(sentS0==0x3c);
  inject(frame(5000,0xc7));serviceLink();assert(sentS0==0x1c);
  delay(5100);serviceLink();assert(!profile);
  assert(arm("34")==200);delay(600001);serviceLink();assert(!profile);
  std::cout<<"PASS RC4 four exact profiles, auth, no heat, timeout, 13 MAC and dynamic transitions\n";
  assert(web.call("/save",HTTP_POST,{{"op","updated"}})==200);
  delay(2001);loop();assert(ESP.restarted);
  std::cout<<"PASS 24 simulated hours, silent MCU with TX echo, loss and recovery\n";
}
