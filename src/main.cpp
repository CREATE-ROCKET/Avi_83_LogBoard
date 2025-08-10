#include <Arduino.h>
#include <SPICREATE.h>
#include <ICM20602.h>
#include <LPS25HB.h>
#include <CANCREATE.h>
#include "driver/pcnt.h"

#define LED1 41
#define LED2 42
#define min1 8
#define min2 18
#define NICHROME 1
#define SPICLOCK 6
#define SPIMISO 15
#define SPIMOSI 7
#define ICMCS 16
#define LPSCS 17
#define SPIFREQ 1200000
#define FLIGHTPIN 47
#define CAN_RX 4
#define CAN_TX 5

#define mencA 45
#define mencB 48

#define counterperiod 20
// #define
// #define

ICM icm20602;
LPS lps;
SPICREATE::SPICreate SPI2;
CAN_CREATE CAN;

int MODE = 1;//1:待機状態、2:離床検知前状態、3:燃焼中状態、4:燃焼終了後状態、5:減速機構作動状態

int lpslogcount = 0;
int16_t ICM_data[6];
uint8_t LPS_data[3];




int A;
int P;
int P_sample[4];//5回のサンプル
int P_ave1;
int P_ave2;
int Pjudge = 0;
int P_index;
char LPS_buf[4000];
int Pbuf_index = 0;


int Abuf1[20];//離床判定用
char ICM_buf[4000];//3軸＋タイムスタンプで40を約100回分格納
int icmlogtime = 0;
int lpslogtime = 0;
int appendtime = 0;
int paraopentime;
int buf_index = 0;
int icmrecord_count = 0;
int lpsrecord_count = 0;
int Ajudge = 0;

int liftofftime = 0;

int Abuf2[100];//書き込み用①
char Abuf3[100][32];//書き込み前のコピー用

int ABC = 0;
int AS = 0;
int Aave = 0;

int pincount = 0;

int16_t angle = 0;
int16_t rollcount = 0;
int starttime = 0;

bool logstop = false;

bool icmgetflag = false;
bool icmlogged = false;
bool lpsgetflag =false;
bool lpslogged = false;

bool Liftoff = false;
bool ICMappendflag = false;
bool LPSappendflag = false;
bool paraOpen = false;
// put function declarations here:
int myFunction(int, int);

hw_timer_t* timer = NULL;

#include "SD_MMC.h"
 
 #ifdef CONFIG_IDF_TARGET_ESP32S3
 // Default pins for ESP-S3
 // Warning: ESP32-S3-WROOM-2 is using most of the default GPIOs (33-37) to interface with on-board OPI flash.
 //   If the SD_MMC is initialized with default pins it will result in rebooting loop - please
 //   reassign the pins elsewhere using the mentioned command `setPins`.
 // Note: ESP32-S3-WROOM-1 does not have GPIO 33 and 34 broken out.
 // Note: if it's ok to use default pins, you do not need to call the setPins
 int clk = 10;
 int cmd = 11;
 int d0 = 9;
 int d1 = 46;
 int d2 = 21;
 int d3 = 13;  // GPIO 34 is not broken-out on ESP32-S3-DevKitC-1 v1.1
 #endif

void appendFile(fs::FS &fs, const char *path, const char *message) {
   //Serial.printf("Appending to file: %s\n", path);
 
   File file = fs.open(path, FILE_APPEND);
   if (!file) {
     //Serial.println("Failed to open file for appending");
     return;
   }
   if (file.print(message)) {
     //Serial.println("Message appended");
     appendtime = millis() / 1000;
   } else {
     Serial.println("Append failed");
   }
}
 

IRAM_ATTR void counter() // 1msで呼ばれる
{
  lpslogcount++;
  if(lpslogcount >= 40){//40msに１回LPSのログをとるフラグを立てる
    lpsgetflag = true;
    lpslogcount = 0;
  }
  
  icmgetflag = true;

  if(lpslogged){
    lpslogged = false;
    int LEN = snprintf(&LPS_buf[Pbuf_index], sizeof(LPS_buf) - Pbuf_index,"%ld,%d,%d,%d\n", LPS_data[0], LPS_data[1], LPS_data[2], lpslogtime);

    if (LEN > 0 && P + LEN < sizeof(LPS_buf)) {
    Pbuf_index += LEN;
    lpsrecord_count++;
    } else {
    timerAlarmDisable(timer);
    ICMappendflag = true;
    }

    // 100件溜まったら書き込み
    if (lpsrecord_count >= 100) {
      timerAlarmDisable(timer);
      LPSappendflag = true;
    }

    P = (LPS_data[0] + LPS_data[1]*256 + LPS_data[2]*65536)*100 / 4096;

    P_sample[P_index] = P;
    P_index++;
    if (P_index >= 4)
    {
      P_ave2 = P_ave1;
      P_ave1 = (P_sample[0] + P_sample[1] + P_sample[2] + P_sample[3] + P_sample[4])/5;

      if(P_ave1 > P_ave2){
        Pjudge++;
        if (Pjudge > 5 && MODE == 4)
        {
          MODE = 5;//減速機構作動
          //open by pressure
        }
        
      }
      else{
        Pjudge = 0;
      }
      

    }
    




  }


  if (icmlogged)
  { icmlogged = false;
    int len = snprintf(&ICM_buf[buf_index], sizeof(ICM_buf) - buf_index,"%ld,%d,%d,%d\n", ICM_data[0], ICM_data[1], ICM_data[2], icmlogtime);

    if (len > 0 && buf_index + len < sizeof(ICM_buf)) {
    buf_index += len;
    icmrecord_count++;
    } else {
    timerAlarmDisable(timer);
    ICMappendflag = true;
    }

    // 100件溜まったら書き込み
    if (icmrecord_count >= 100) {
      timerAlarmDisable(timer);
      ICMappendflag = true;
    }

    A = (ICM_data[0]*ICM_data[0] + ICM_data[1]*ICM_data[1] + ICM_data[2]*ICM_data[2])*8*8/16384/16384;

    Abuf1[ABC % 20] = A;
    ABC++;
    if (ABC % 20 == 19)//20回の平均計算
    {
     for (int i = 0; i < 20; i++)
     {
      AS += Abuf1[i];
     }
     Aave = AS /20;
     AS = 0;
     
     if (Aave > 4)
     {
      Ajudge++;
     }
     else{
      Ajudge = 0;
     }
     if (Ajudge > 5 && MODE == 2)
     {
        MODE = 3;//離床
        liftofftime = millis() - 100;
     }
     
     
    }

  }
  

  if (digitalRead(FLIGHTPIN) == LOW)
  {
    pincount++;
    if (pincount > 100 && MODE == 2)
      {
        MODE = 3;//離床
        liftofftime = millis() - 100;
      }
    }
    else{
      pincount = 0;
    }
  
  
 

    


  
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  delay(1000);
  pinMode(ICMCS, OUTPUT);
  digitalWrite(ICMCS, HIGH);  // ← 通信開始前は必ずHIGHに
  delay(10);  // ← 念のため少し待つ
  pinMode(LPSCS, OUTPUT);
  digitalWrite(LPSCS, HIGH);  // ← 通信開始前は必ずHIGHに
  delay(10);  // ← 念のため少し待つ
  SPI2.begin(HSPI, SPICLOCK, SPIMISO, SPIMOSI);
  icm20602.begin(&SPI2, ICMCS, SPIFREQ);
  lps.begin(&SPI2, LPSCS, SPIFREQ);

  pinMode(FLIGHTPIN, INPUT);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  digitalWrite(LED2, HIGH);

  pcnt_config_t pcnt_config1 = {};
  pcnt_config1.pulse_gpio_num = mencA;
  pcnt_config1.ctrl_gpio_num  = mencB;
  pcnt_config1.lctrl_mode     = PCNT_MODE_KEEP;
  pcnt_config1.hctrl_mode     = PCNT_MODE_REVERSE;
  pcnt_config1.pos_mode       = PCNT_COUNT_INC;
  pcnt_config1.neg_mode       = PCNT_COUNT_DEC;
  pcnt_config1.counter_h_lim  = 32767;
  pcnt_config1.counter_l_lim  = -32768;
  pcnt_config1.unit           = PCNT_UNIT_0;
  pcnt_config1.channel        = PCNT_CHANNEL_0;

  pcnt_unit_config(&pcnt_config1);
  // pcnt_unit_config(&pcnt_config2);

  pcnt_counter_pause(PCNT_UNIT_0);
  pcnt_counter_clear(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);


  timer = timerBegin(0, 80, true);  // 第1引数はタイマー番号（0～3）、80で分周
  timerAttachInterrupt(timer, &counter, true);
  timerAlarmWrite(timer, counterperiod * 1000, true);  // 20ms周期 = 20,000us
  timerAlarmEnable(timer);

  if(! SD_MMC.setPins(clk, cmd, d0, d1, d2, d3)){
       Serial.println("Pin change failed!");
       return;
    }

  //  while(!Serial){
  //  }

 
   if (!SD_MMC.begin("/sdcard", true)) {
     Serial.println("Card Mount Failed");
     return;
   }
   uint8_t cardType = SD_MMC.cardType();
 
   if (cardType == CARD_NONE) {
     Serial.println("No SD_MMC card attached");
     return;
   }
 
   Serial.print("SD_MMC Card Type: ");
   if (cardType == CARD_MMC) {
     Serial.println("MMC");
   } else if (cardType == CARD_SD) {
     Serial.println("SDSC");
   } else if (cardType == CARD_SDHC) {
     Serial.println("SDHC");
   } else {
     Serial.println("UNKNOWN");
   }
 
   uint64_t cardSize = SD_MMC.cardSize() / (1024 * 1024);
   Serial.printf("SD_MMC Card Size: %lluMB\n", cardSize);

   appendFile(SD_MMC, "/reefinglog.txt", "\n\n\n\nlogdebug\n");
}

void loop() {
   if (CAN.available()) {
    char data;
    if (CAN.read(&data) == 0) { // Read data from CAN
      Serial.print("Received: ");
      Serial.println(data);
      if(data=='q'){
       while(1){
        delay(1000);
        Serial.println("Stop");
        digitalWrite(LED1, LOW);
        digitalWrite(LED2, LOW);
       }
      }
      if(data=='O'&&MODE == 1){
        digitalWrite(min1, HIGH);
        delay(300);
      }
      if(data=='C'&&MODE == 1){
        digitalWrite(min2, HIGH);
        delay(300);
      }
      if(data=='S'){//シーケンスを停止し、待機状態へ
        MODE == 1;
        digitalWrite(min1,LOW);
        digitalWrite(min2,LOW);
      }
      if(data=='B'&&MODE == 1){//コマンド受信により離床検知前状態へ
        MODE == 2;
        digitalWrite(min1,HIGH);
        digitalWrite(min2,HIGH);
      }
    } else {
      Serial.println("Failed to read CAN data");
    }
  }
  // put your main code here, to run repeatedly:
  // if (pincount > 1000)
  // {
  //   Liftoff = true;
  // }
  if(MODE != 1){//待機状態はログを取らない
     if(icmgetflag&&MODE != 1){
     icm20602.Get(ICM_data);
     icmlogtime = millis();
     icmgetflag = false;
     icmlogged = true;
    }

    if(lpsgetflag&&MODE != 1){
     lps.Get(LPS_data);
     lpslogtime = millis();
     lpsgetflag = false;
     lpslogged = true;
    }
  }
  else{
    if(millis() % 200 < 100){
      digitalWrite(LED2, HIGH);
    }
    else{
      digitalWrite(LED2, LOW);
    }
  }
  

  // if(maxAave > 4){
  //   Liftoff = true;

  // }

  if (millis() - liftofftime > 9000 && MODE == 3)
  {
    MODE = 4;//燃焼終了
    Pjudge = 0;
  }

  if (millis() - liftofftime > 23000 && MODE == 4){
    MODE = 5;//減速機構作動
    //paraopen by time
    digitalWrite(min2, LOW);
    paraopentime = millis();

  }

  if(MODE = 5 && millis() - paraopentime > 300){
    digitalWrite(min2, HIGH);
    if (millis() - paraopentime > 1000)
    {
      digitalWrite(NICHROME, HIGH);
    }
    else if (millis() - paraopentime > 11000)
    {
      digitalWrite(NICHROME, LOW);
      MODE = 6;
    }

  }


 if (ICMappendflag) {
    appendFile(SD_MMC, "/ICMlog.txt", ICM_buf);
    memset(ICM_buf, 0, sizeof(ICM_buf));
    icmrecord_count = 0;
    appendtime = millis();
    ICMappendflag = false;
    buf_index = 0;
    timerAlarmEnable(timer);
  }

 if(LPSappendflag){
  appendFile(SD_MMC, "/LPSlog.text", LPS_buf);
  memset(LPS_buf, 0, sizeof(LPS_buf));
  lpsrecord_count = 0;
  appendtime = millis();
  LPSappendflag = false;
  Pbuf_index = 0;
  timerAlarmEnable(timer);
 }
  
}

