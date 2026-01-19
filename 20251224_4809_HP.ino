//errors: 11-unsuccess defneg 100 cycles; 22-(t_hi-t_evap)<30; 44 temp sens error ; 77 presostat; 88 user complete stop ;99 wrong config
// Steps=500 ///if (intValue==500){flag_eev_fix_on_nulst=1;EEPROM.put(100, flag_eev_fix_on_nulst);eev_runToNewPosition(nulst);break;}
// Steps=501  ///if (intValue==501){flag_eev_fix_on_nulst=0;EEPROM.put(100, flag_eev_fix_on_nulst);eev_runToNewPosition(nulst);break;}
// s_SH=15 means need SH=1.5  AND  if you need SH=-1.5 type: s_SH=315  s_SH=500 forbid SH control
//SH=500  //if (intValue==500){need_SH = 200;EEPROM.put(46, need_SH);eev_manual_flag = 0;break; }
//23_12_22 eev dunan  dirty workaround
//28_12_22 newboard, analog read  scedule 24 hour array with _troocode in m max   byte  t_room_max[24]
//d3-comp d4-vent d5-4way d6-cpump d8,9,10,11-eev PORTB B00001111
// a0,1,2,3,6,7, D2 temp sensors
//t_hi=a_temp(A0);  t_ret=a_temp(A1);  t_ul=a_temp(A2);  t_evap=a_temp(A3);  t_suct=a_temp(A6);  t_room=  a_temp(A7);
// 2023 01 06  new parsing, async web 8266  commented  end 18b20, eeprom init
//add status in uart packet
//2023 01 08 t max night eprom, need SH eprom  negative_defrost_steps=nulst;
// added  minst eeprom  16 jan 2023 calibration   :s_calib=215;   -> calibration to 21.5
// incorrect protection while neg defrost 20 janv 23
// connect =5v  with relays thru pressostat and monitor by pin d12
//15 02 2023 neg def steps eeprom
// 2023 03 05 presostat flag eeprom read print
// 2023  10 15  eev pid  mod correction SH if  t_hi for 5 min higher than 80
//2023 10 17 correct 4way_inv, compressor routine issue
//20231018 status1 fix 20231019  dangerous bug fix force start.
//20231020 cstop force exit, constrain steps -
//20232021  t_ret uart command   set_t_ret=50; 20231022 step loss issue. dwa for broken eev magnet
// infinite loop in steps_do?
//20231028 status info defneg nonstop 20231031  remove turn_on flag protect_flag ; air air/ dfnf

//20231101  eev init error, eev init routine// protect drops force flag
///20231108 c_stop status,   temp errors 1109   defrost continues protect // 5min defrost start pause
//NAT_IGOR  thermostat_pin
//20231112 blow ng error
//20231113 analog read error 1115 Gleb 1117 status =0, float td
//20231120 main_millis = millis(); in defrosts  and protec-t t_hi-t_suct
//20231122 eev timeout need SH low  1123 protect defrost error fixed and   millis()- compressor_last_on_millis> 4500000 for defrost
//20231124 (millis()-compressor_last_on_millis) in c_stop22 error fixed
//20231126 full_eev_init1(480,0) added for lost steps correction and eev_timeout = 180; 
//20231127 SH again fixed, if (protect_flag == 1) { return;} in def_neg  1128 add constrain in eev run to new
//20231129 //eev_timeout eeprom   eevtmt force_on_hours = 0; in c_stop t_hi_eev_down for 5 steps eevper eeverr
//20231129 eev_lim1 and 2  cycle_minutes_minimum_limit in eeprom eev_ init to nulst eevfulinit added command
//20231130 eev_gotonulst added  
//20231204 eev_period moved to eev()
//conf_var==1001- pressostat active
//20231207 added: kp=kp*(err<-3?4:1);    if(err<=1-eev_err){constrain_steps_minus=-1*eev_lim2;}
// 20231210   in protection: if (status_hp !=3||status_hp !=2)  kp1=kp*(err>(4+(float)need_SH/10)?4:1);
//have to add nulst_neg5,  nulst_15 and interpolate nulst  config variable ?
//20231211 if(err>(3+(float)need_SH/10)){kp1=kp*4;}  1214 alarm_delay = 400;
//20231217 if (alarm11 != 1){alarm_delay1=alarm_delay*4;}
//20231218  if(err<ekpx4m||err>ekpx4){kp1=kp*4;}
//20231220 if (status_hp  != 4){alarm_delay1=alarm_delay*3;}
//20231222 if((millis()-compressor_last_on_millis) > 1800000 && abs(err)>5)
//20231224 if (flag_4way == 0){valve_on(); my_Delay(10000);valve_off();}
//20240101 comp_on_time += (millis() - last_read_stat_millis) 
//2024tltr  //tltr  test lines to remove 
//20240107 SH=SH_mean/index_SH; SH_mean=0;  index_SH=0;  #if (INSULSLAB == 1)  t_ret_max_day=27-t_ul*t_ret_max_day/100.
//20240111 EEPROM.put(92, t_ret_max_at_minus10); if (cycle_minutes < cycle_minutes_minimum_limit&&alarm11 != 3&&t_ret<40){  alarm11 = 0 ; }  //insulslab 
//20240112 t_ret_max_day1=t_ret_max_at_minus10-(t_ul+10)*t_ret_max_day/100. if (force_on_hours == 1&&t_ret<40&&alarm11 != 3&&alarm11 != 8) {  alarm11 = 0 ;status_hp = 9; } 
//20240208 byte force_on_hours = 0 ;if (hours==22&&minutes<15){          break;        } k_k= t_ret_max_day-29
//20240310  #pragma message "HOT STEAM" case 1001: 
//20241006  t_ul<t_suct ///
//2024110304 //my_delay td unsigned long
//20241108 if(err<=ekpx4m){constrain_steps_minus=-eev_lim2;} 
//20241114 void protection() { protection_prot(); protection_wait();}
//20241122 if (cycle_minutes < cycle_minutes_minimum_limit && alarm11 != 3 && alarm11 != 1 && t_ret<40&&tariff_hi == 0){  alarm11 = 0 ; }  //insulslab 
//20241124 if(t_hi>89){ SERIAL.print(F( "T_HI--") ); SERIAL.println(t_hi); return 1;}
//20241124 conf_var=1007  eev fixed on nulst
//20241203 if(t_ul - t_evap>= defrost_delta || t_ul-t_suct>= defrost_delta )#define
//20241218 if(millis()-defrost_millis > 1500000)  if (recievedFlag) {print_values(); recievedFlag = 0;}
//if(t_hi<t_hi_eev_down-30&&cycle_minutes>=15){ SERIAL.print(F( "T_HI- LOW") ); SERIAL.println(t_hi); return -hidwnst;} 
//20241220 if(t_hi>50&&need_DSH!=0)if (intValue>300){intValue=-intValue+300;}   need_SH = constrain(intValue, -40, 60);
//20241222 if(t_hi>t_hi_eev_down&&eev_calc<hidwnst){ SERIAL.print(F( "T_HI- HI") ); SERIAL.println(t_hi); return hidwnst;}
//20241228 if(need_SH==200){dsh_control=1;SERIAL.println(F( "DSH_CTRL") );}
//20250110 on_pin_comp = 1;   NEW BOARD
//20250120  if (intValue==501){flag_eev_fix_on_nulst=0
//20250121 if (need_DSH!=0&&cycle_minutes>=15&&t_hi>50)
//20250129 void my_wdtreset(){wdt_reset();  digitalWrite(my_led, 1);  delay(1); digitalWrite(my_led, 0); }
// if  (  (begin_plus_force_on_minutes < millis() / 60000)||millis()<120000) {  force_on_hours = 0;   }  // workaround millis overflow
//20251012 D = (float)(err - prevErr) * kd / dt;  fforce
//20251016  while(i_delay<=30     it was 10){i_delay++; digitalWrite(my_led, 1);   moved : if (force_on_hours !=0 ) {  alarm11 = 0 ;status_hp = 9; } 
//  if (flag_4way == 0){valve_on(); my_Delay(180000);valve_off();} have to be chanded 
//20251023 4809 
//20251110 #define PRESSOSTAT_PIN_Olya // implemented as cfg
//20251111 if(insslab==1){t_ret_max_day=constrain(intValue,0,100); EEPROM.put(70, t_ret_max_day);}   if  (fwinv==0){      valve_off();     } CALIBRATION is on
 // 20251115   if(millis()-prot_wait_millis>alarm_delay_min*60000) {          break;        }    adlay =alarm_delay_min default 20
 //20251118  pprotection changed
 //20251130   if(eco>0&&eco<20){    if(t_ul>=eco){ t_room_max = t_room_max_night; } else{ t_room_max = 15; }        }
 //const char s_init[] = "s_init=";   // reset init=1    eprom init =2   steps init =3
 //20251204   EEPROM.put(102, t_hi_eev_up);         hiup
 //20251205 const char s_dfng[] = "s_dfng=";   // 1 force defrost negative    2 pozitive
 //20251227    if (i > 100 && (ii==33||ii==22||i==11)) {SERIAL.print(F( "C1_stop timeout") );      break;    } 
// 20251229  err33_flag=bitRead(conf_var,6);     SERIAL.print(F( "ERR33_FLAG= ") );SERIAL.println(err33_flag); 
#define REVISION 20251231
//tltr  test lines to remove   to find functions:  pprot ccomp iini  eeev ccompu
#define NANO328
//#define NANO4809
//#define NEWBOARD     // for standadrd relay only cOMPRESSOR
#define NEWBOARD_ALL_RELAYS_IS_STANDARD

#define THERMOSTAT_PIN
#define ANALOG_SENSORS
//#define DIGITAL_SENSORS
#define ROOM_TMAX 32
#define pressostat_pin 12  ///   for v1 board 12
#define thermostat_pin 2   /// error in v2   13
uint16_t conf_var= 2; // 1 4winv,2 norm_df,3 airair,4 insslab,5 prsst,6 prsst_flag
 
 //   1            2           4            8        16            32               64- err33_flag  128-dp_flag
// 0=no inv 4w, 1=norm df, 0=no inssls, 0=no air, prsst=0= Olya, no prsst flag =    conf_var=2   // Olyas case it means open pressostat gives high level=error
// 0=no inv 4w, norm df, no inssls, no air, prsst=1= norm, no prsst flag =    conf_var=18
// inv 4W ,   fast df, no inssls, no air, prsst= norm, no prsst flag =    conf_var=17
// inv 4W ,   fast df,    inssls, no air, prsst= norm, no prsst flag =    conf_var=21
// 0=no inv 4w, fast df, no inssls, no air, prsst=1= norm, no prsst flag =    conf_var=16  Leonid
//inv 4W ,   fast df, no inssls, no air, prsst= norm, no prsst flag =   err33_flag=off  DP=off     conf_var=81  17+64+128=209
byte init_key =12;//68  ////kkey



#include <avr/wdt.h> // WDTO_15MS, WDTO_30MS, WDT
//#include <Arduino.h>
//#include <U8x8lib.h>
#include <Wire.h>
#include <EEPROM.h>
#include <DS1307RTC.h>
#define NO_DISP
//#include <RtcDS3231.h>
//RtcDS3231<TwoWire> Rtc(Wire);

#define init_addr     255  // 1023  //   4809 has 256k eeprom
#define TEMPERATURE_PRECISION 11

#ifdef NANO328
#define SERIAL Serial /// 328
#endif
#ifdef NANO4809
#define SERIAL Serial1 /// 4809
#endif


#define STEPS 480
#define const_delay 3000
//// #include "/root/Arduino/HP_nov2021_09_eev/straza_aydar" //
//u

//
//#define DISPLAY_ON8x8

//#define BSCLC


//#define BREZIK
#define TEST


const byte my_led = 13;
const byte comp = 3; /// compressor pin   3-default   6-Czhu
const byte vent = 4; // vent pin       
const byte valve = 5; /// 3x valve
const byte c_pump = 6; // cirk pump 6 default 3-Czhu
const byte c_pump1 = 7;
//const byte c_pump = 4;//zvornik kostya
//const byte vent = 6; // zvornik kostya





//
const unsigned long HP_id = REVISION;//20231018;



byte defrost_delta = 17; // defrost begins if delta exceeds defrost_delta default 11

byte t_stop_dn = 7; // temp to stop negative defrost
//int pre_heat = 21; /// Ð´Ð»Ñ Ð½Ðµ Ð¾Ð±Ð¼ÐµÑÐ·Ð°Ð½Ð¸Ñ Ð½Ð± Ð¿ÑÐ¸ 9 Ð³ÑÐ°Ð´ÑÑÐ°Ñ Ð¸ ÑÐ¾Ð»Ð¾Ð´Ð½Ð¾Ð¹ ÑÐ¸ÑÑÐµÐ¼Ðµ
byte  t_room_max_day = 17, t_room_max_night = 30;
//byte delay_night = 50; byte delay_day_short = 60; byte delay_day_long = 120;
//float preheat_pause_const = 5;
byte t_stop_dp = 15; //float t_stop_dp = 0.5; //1.0
uint8_t t_ret_max_day = 41; uint8_t t_ret_max_day1 = 41,t_ret_max_at_minus10=40;byte t_positive_defrost = 2;
boolean brezik = 0; boolean bsclc = 1; boolean air = 1;
byte hour22_hi_to_lo = 22; byte hour6_lo_to_hi = 6;
int nulst = STEPS / 2.2;
byte hidwnst=1;
int eco=-30;
int negative_defrost_steps = 150; 
int  need_SH = 15, need_DSH = 30; int ekpx4=5, ekpx4m=-2;
//float need_SH = 4;   // ÐÐ°Ð´Ð°Ð½Ð½Ð¾Ðµ Ð·Ð½Ð°ÑÐµÐ½Ð¸Ðµ Ð¿ÐµÑÐµÐ³ÑÐµÐ²Ð°
int eev_current_position = STEPS, POWER=1500;
//float power = POWER/1000;
//float power=1.15;
int minst = STEPS / 11  ;         // Ð¼Ð¸Ð½Ð¸Ð¼Ð°Ð»ÑÐ½Ð¾Ðµ ÑÐ¸ÑÐ»Ð¾ ÑÐ°Ð³Ð¾Ð² Ð¾ÑÐºÑÑÑÐ¸Ñ Ð­Ð Ð. 66
 //ÐºÐ»ÑÑ Ð¿ÐµÑÐ²Ð¾Ð¹ Ð·Ð°Ð¿Ð¸ÑÐ¸ Ð² ÐµÐ¿ÑÐ¾Ð¼, Ð¿Ð¾Ð¼ÐµÐ½ÑÑÑ ÐµÑÐ»Ð¸ Ð´Ð¾Ð±Ð°Ð²Ð»ÑÑÑÑÑ Ð½Ð°ÑÑÑÐ¾Ð¹ÐºÐ¸ Ð² ÐµÐ¿ÑÐ¾Ð¼
//#define print_u8x8  empty_funct
//int conf_var=1000;










void send_serial_data(); void eev_runToNewPosition(int new_pos); void read_1();






//boolean turn_on = 1;
 
//boolean eeprom_flag = 0;
//boolean defrost_count_flag = 0;
byte force_on_hours = 0 ;
boolean tariff_hi = 0;
boolean on_pin = 0,on_pin_comp = 0;     ////// for useful modeswitch of rrelay
boolean off_pin = 1,off_pin_comp = 1;

boolean dsh_control=0,sh_control=0;
boolean flag_eev_fix_on_nulst=0,flag_cpump=1,flag_cpump1=0;   //  if(t_ret>30) {  c_pump1_on();};
boolean protect_flag = 1; /// protection flag
boolean alarm1 = 0;
boolean fwinv=0; boolean normdf=1;boolean  airair=0; boolean insslab=0;boolean prsst=0;boolean prsst_flag=0;
 boolean presostat_flag = 0,err33_flag=0,dp_flag=0;
boolean flag_err_tempsensors=0;
byte alarm11 = 0, status_hp = 0;
//almost_defrost_counter = 0; //


int defrost_neg_count = 0; int defrost_pos_count = 0;

//int led_State = 0;
byte alarm_delay = 100;uint8_t alarm_delay_min= 20;
byte hours = 0;
byte minutes = 1;
//int our_status = 0;
//////// useful timing setting default 10000
//int preheat_count = 10;
int err__counter = 0, startup_counter = 0;
int t_room_err = 0, t_ul_err = 0, t_evap_err = 0, t_suct_err = 0, t_ret_err = 0, t_hi_err = 0;
//    1              2         3            4            5          6
int cycle_minutes = 0;
 int eev_timeout = 180, eev_period=5000;
 byte t_hi_eev_down=82,t_hi_eev_up=54,eev_lim1=2,eev_lim2=5;
///////////////////////////////////////////////////////////////////////////////protection settings

int coeff_calib[9];
int t_room_max = t_room_max_day; int t_ret_max = t_ret_max_day; //int t_user_set_day = 19;
int t_evap_min = -30;

int t_ul_min = -20;
int t_ul_max = 25;
int t_hi_min = -37;
int t_hi_max = 95;



unsigned long   compressor_last_on_millis = 0,
                begin_plus_force_on_minutes= 100;
unsigned long comp_on_day_time = 0, comp_on_night_time = 0;
bool compressor_flag = 0; // ÑÐ»Ð°Ð³ Ð²ÐºÐ»ÑÑÐµÐ½ Ð»Ð¸ ÐºÐ¾Ð¼Ð¿ÑÐµÑÑÐ¾Ñ
//////////////////////////////

float t_ul;
float t_hi;
float t_ret;
float t_room;
float t_suct, t_evap;
float delta_t1;
unsigned long  uptime = 0, uptime_eeprom = 0; // time
int i = 0; // cycles counter
int error_temp_count = 0;


////////////////////////////////////////////////eev_begin

//#define STEPS 480

boolean eev_manual_flag = 0; //eev_to_open=!eev_to_close;

int st = minst;          //ÑÑÑÐ°Ð½Ð¾Ð²ÐºÐ° Ð­Ð Ð Ð² Ð¼Ð¸Ð½Ð¸Ð¼Ð°Ð»ÑÐ½Ð¾ Ð¾ÑÐºÑÑÑÐ¾Ðµ ÑÐ¾ÑÑÐ¾ÑÐ½Ð¸Ðµ.

float err = 0, SH = 0;
byte kp = STEPS / 10;           // ÐÐ¾ÑÑ Ð¿ÑÐ¾Ð¿Ð¾ÑÑ.
byte kd = STEPS / 10;            // ÐÐ¾ÑÑ Ð´Ð¸ÑÑ.


unsigned long currentMillis_eev = 0,  eev_reset_counter=0,main_millis = 0;
unsigned long defrost_millis = 0; float dt = 1;
byte hours_comp_off, minutes_comp_off,hours_comp_on, minutes_comp_on, cycle_minutes_minimum_limit = 60; //45 ;


//float  D = 0, integral = 0;
//cconstrain
/*
 int c1oonstrain(int amt1,int low1,int high1){   
   if(amt1>=high1){return high1;}
   if(amt1<=low1){return low1;}
   return amt1;
   }
*/

byte dl = 25;

void eev_runToNewPosition(int new_pos)
{

 // my_Delay(dl);
   new_pos = constrain(new_pos, minst, STEPS);

  if (new_pos == eev_current_position)    {return;}
//if (new_pos <= minst){new_pos=minst;}
//if (new_pos >= STEPS){new_pos=STEPS;}
  SERIAL.print(F("EEV move "));
  SERIAL.print(eev_current_position);
  SERIAL.print(F(" -> "));
  SERIAL.print(new_pos); // if (abs(eev_current_position- new_pos)>10)


steps_do(eev_current_position, new_pos);  eev_current_position = new_pos;
}


//ssteps


void steps_do( int start_step,  int stop_step)
//D8=4 d9=3 d10=2 d11=1    DIRECTION
{ // uint8_t oldSREG = SREG;
  //	cli();
  uint8_t motor_pin_1=11;
 uint8_t motor_pin_2=10;
 uint8_t motor_pin_3=9;
 uint8_t motor_pin_4=8;

 
  int delta = start_step < stop_step ? 1 : -1;
  int step_count=0;
  for (int i = start_step + delta;; i += delta) {step_count++; 


   
    switch (i & 7) {
      case 0:  digitalWrite(motor_pin_1, 1);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 1); break;  //1001
      case 1: digitalWrite(motor_pin_1, 1);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 0); break;  //1000
      case 2: digitalWrite(motor_pin_1, 1);digitalWrite(motor_pin_2, 1);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 0); break; //1100
      case 3: digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 1);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 0); break;  //0100
      case 4:digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 1);digitalWrite(motor_pin_3, 1);digitalWrite(motor_pin_4, 0); break;  //0110
      case 5:digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 1);digitalWrite(motor_pin_4, 0);  break;  //0010
      case 6: digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 1);digitalWrite(motor_pin_4, 1); break;  //0011
      case 7:digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 1); break;  //0001
    }
   
    my_Delay(dl); // SERIAL.print(F("EEV move ")); delay(2000);
    if (i == stop_step||step_count>500)     {break;}

    //SERIAL.println(step_count);
   // if (step_count>500) { err__counter++;EEPROM.put(42, err__counter);complete_stop(77);}
  
  }

 // PORTB = PORTB_before_mask | 0;
  digitalWrite(motor_pin_1, 0);digitalWrite(motor_pin_2, 0);digitalWrite(motor_pin_3, 0);digitalWrite(motor_pin_4, 0);
  my_Delay(dl);
}









///cccompute ppid
int computePID(float err) {
  int8_t constrain_steps=eev_lim1; 
  int8_t constrain_steps_minus=-eev_lim1;
  static float  prevErr,P;
  float  D=0;
  int kp1=kp;
   
    
 //if(need_SH==200){sh_control=0;SERIAL.println(F( "SH_CTRL") );}else{sh_control=1;}
//if(need_DSH==0){dsh_control=0;SERIAL.println(F( "SH_CTRL") ); } else{dsh_control=1;}

//if(need_DSH==0&&need_SH==200){flag_eev_fix_on_nulst=1;}
if(flag_eev_fix_on_nulst==1||(need_DSH==0&&need_SH==200)){
if(t_hi>t_hi_eev_down){ SERIAL.print(F( "T_HIctrl-HI ") ); SERIAL.println(t_hi); return hidwnst;} 
if(t_hi<t_hi_eev_up&&cycle_minutes>=10){ SERIAL.print(F( "T_HIctrl-LOW ") ); SERIAL.println(t_hi); return -hidwnst;} 
SERIAL.print(F( "T_HIctrl-OK") ); return 0;  
}


if(err<=ekpx4m){kp1=kp*4;constrain_steps_minus=-eev_lim2;}   
if(err>=ekpx4){kp1=kp*4;constrain_steps=eev_lim2;}

  D = (float)(err - prevErr) * kd / dt;
  P = P  +(float)err * (kp1 / 50.01);

  SERIAL.print(F( "KP1------") ); SERIAL.println(kp1  ); 
  SERIAL.print(F( "ERR=") ); SERIAL.print(err  );
  SERIAL.print(F( "  PROP=") ); SERIAL.print(P  );
  SERIAL.print(F( "  DIFF=") ); SERIAL.println(D  );

  prevErr = err;

  int eev_calc = P +  D; 
  if(abs(eev_calc)>=1){P=0;} 
      




if(t_hi>t_hi_eev_down&&eev_calc<hidwnst){SERIAL.println(F( "kp..t_hi-HI ") );  return hidwnst;} 
if(t_hi<t_hi_eev_up&&cycle_minutes>=10&&eev_calc>-hidwnst){ SERIAL.println(F( "kp..t_hi-LOW ") ); return -hidwnst;} 



  
  return constrain( eev_calc, constrain_steps_minus, constrain_steps);
  
}




///eeev

void eev() { 
static unsigned long prev_ms = 0 ;
//static float SH_mean=0;
static float err_mean=0;
static byte index_SH=0;
#ifdef  DIGITAL_SENSORS
  d_temp_reading();
#endif
#ifdef ANALOG_SENSORS
  a_temp_reading();
#endif
if(flag_eev_fix_on_nulst==0&&need_DSH==0&&need_SH==200){complete_stop(99);}
 if(need_SH != 200) {  SH = t_suct - t_evap; err = SH - (float)need_SH / 10;  }

if (need_DSH!=0){
if(t_hi>50||cycle_minutes>=15) 
{
  SH = t_hi - t_ret; err = SH - need_DSH ;  SERIAL.println(F( "....DSH_CTRL") );  }
}

err_mean+=err;  index_SH++;SERIAL.print(F( "ERR_SUM=") );SERIAL.println(err_mean);   //tltr
if((millis()-currentMillis_eev)< eev_period){SERIAL.println(F( "EEV_WAIT") );return;}
err=err_mean/index_SH; err_mean=0;  index_SH=0; SERIAL.print(F( "ERR_PID=") );SERIAL.println(err);   //tltr

//SH_mean+=SH;  index_SH++;SERIAL.print(F( "SH_SUM=") );SERIAL.println(SH_mean);   //tltr
//if((millis()-currentMillis_eev)< eev_period){SERIAL.println(F( "EEV_WAIT") );return;}
//SH=SH_mean/index_SH; SH_mean=0;  index_SH=0; SERIAL.print(F( "SH_PID=") );SERIAL.println(SH);   //tltr

 if (prev_ms == 0) {    prev_ms = currentMillis_eev - 1000;  }    currentMillis_eev = millis();
    dt = (currentMillis_eev - prev_ms) / 1000.;       prev_ms = currentMillis_eev;


  if (((currentMillis_eev - compressor_last_on_millis ) /1000)< eev_timeout ||  (millis()-defrost_millis)/1000  < eev_timeout ||   eev_manual_flag == 1) {
    SERIAL.print(F( "EEV_DLY=") );SERIAL.println(eev_timeout);
       return;
  }
  
  
  st = eev_current_position + computePID(err);
 int st1=constrain(st, minst, STEPS);
 eev_runToNewPosition(st1);
  

}





////eev_end   ////iinit

void eeprom_init() { // conf_var= 2;
  uptime_eeprom, comp_on_day_time = 0;  comp_on_night_time = 0; defrost_pos_count = 0; defrost_neg_count = 0;error_temp_count = 0; err__counter = 0;   startup_counter = 0; 
  t_stop_dn = 12; need_SH = 10; t_stop_dp = 15; minst = 50; nulst = 130; flag_eev_fix_on_nulst=0;
  kp =30; kd = 40;  defrost_delta = 15; negative_defrost_steps = 470; presostat_flag = 0;POWER=1800;
  t_ret_max_day=38;eev_timeout=121;eev_period=20000;eev_lim1=2;eev_lim2=5; cycle_minutes_minimum_limit = 40;
   ekpx4=3;ekpx4m=0; t_ret_max_at_minus10=45;alarm_delay_min=20;t_hi_eev_down=82;hidwnst=2;need_SH=10;need_DSH=0;//need_DSH=32;
  byte i_c = 0; while (i_c < 8) {    coeff_calib[i_c] = 1000;    i_c++;  }
  SERIAL.println(F("EEPROM_____INIT"));
  EEPROM.put(16, t_room_max_day); EEPROM.put(0, nulst);  EEPROM.put(2, kp); EEPROM.put(4, kd);
  EEPROM.put(8, t_stop_dn); EEPROM.put(20, uptime_eeprom); EEPROM.put(24, comp_on_day_time );
  EEPROM.put(28, comp_on_night_time); EEPROM.put(32, defrost_pos_count);  EEPROM.put(34, defrost_neg_count);
  EEPROM.put(38, error_temp_count); EEPROM.put(40, defrost_delta); EEPROM.put(42, err__counter);
  EEPROM.put(44, startup_counter); EEPROM.put(46, need_SH); EEPROM.put(48, t_room_max_night);
  EEPROM.put(50, minst); EEPROM.put(52, t_stop_dp);
  EEPROM.put(54, coeff_calib[0]); EEPROM.put(56, coeff_calib[1]); EEPROM.put(58, coeff_calib[2]);
  EEPROM.put(60, coeff_calib[3]); EEPROM.put(62, coeff_calib[6]); EEPROM.put(64, coeff_calib[7]);
  EEPROM.put(66, negative_defrost_steps); EEPROM.put(68, presostat_flag);EEPROM.put(70, t_ret_max_day);
  EEPROM.put(72, eev_timeout);EEPROM.put(74, t_hi_eev_down);EEPROM.put(76, eev_period);EEPROM.put(78, eev_lim1);
  EEPROM.put(80, eev_lim2);EEPROM.put(82, cycle_minutes_minimum_limit); EEPROM.put(84, POWER);
  EEPROM.put(86, ekpx4);EEPROM.put(88, conf_var); EEPROM.put(90, ekpx4m); EEPROM.put(92, t_ret_max_at_minus10);
  EEPROM.put(94, alarm_delay_min);EEPROM.put(96, hidwnst);EEPROM.put(98, need_DSH);EEPROM.put(100, flag_eev_fix_on_nulst);
  EEPROM.put(102, t_hi_eev_up);
  my_Delay(2000);
}

void eeprom_read() {
  SERIAL.println(F("EEPROM_READ"));
  EEPROM.get(0, nulst); EEPROM.get(2, kp); EEPROM.get(4, kd); EEPROM.get(8, t_stop_dn); EEPROM.get(16, t_room_max_day);
  EEPROM.get(20, uptime_eeprom); EEPROM.get(24, comp_on_day_time ); EEPROM.get(28, comp_on_night_time );
  EEPROM.get(32, defrost_pos_count);  EEPROM.get(34, defrost_neg_count); EEPROM.get(38, error_temp_count);
  EEPROM.get(40, defrost_delta); EEPROM.get(42, err__counter); EEPROM.get(44, startup_counter);
  EEPROM.get(46, need_SH); EEPROM.get(48, t_room_max_night); EEPROM.get(50, minst); EEPROM.get(52, t_stop_dp);
  EEPROM.get(54, coeff_calib[0]); EEPROM.get(56, coeff_calib[1]); EEPROM.get(58, coeff_calib[2]);
  EEPROM.get(60, coeff_calib[3]); EEPROM.get(62, coeff_calib[6]); EEPROM.get(64, coeff_calib[7]);
  EEPROM.get(66, negative_defrost_steps); EEPROM.get(68, presostat_flag);EEPROM.get(70, t_ret_max_day);
  EEPROM.get(72, eev_timeout);EEPROM.get(74, t_hi_eev_down);EEPROM.get(76, eev_period);
  EEPROM.get(78, eev_lim1);  EEPROM.get(80, eev_lim2);EEPROM.get(82, cycle_minutes_minimum_limit);
  EEPROM.get(84, POWER);EEPROM.get(86, ekpx4);EEPROM.get(88, conf_var);EEPROM.get(90, ekpx4m);
  EEPROM.get(92, t_ret_max_at_minus10);EEPROM.get(94, alarm_delay_min);EEPROM.get(96, hidwnst);EEPROM.get(98, need_DSH);
  EEPROM.get(100, flag_eev_fix_on_nulst);EEPROM.get(102, t_hi_eev_up);
print_values();
 // if (presostat_flag != 0) {    complete_stop(77);  }
  //while(1){SERIAL.println(F("...................")); my_Delay(1000);}//  Ð¿ÑÐ¾Ð²ÐµÑÐºÐ°  watchdog
  // defrost_delta_p=defrost_delta+1;
}
///pprint
void print_values(){
  SERIAL.print(F( "key ") ); SERIAL.println( init_key);
  SERIAL.print(F( "nulst ") ); SERIAL.println( nulst);
  SERIAL.print(F( "T_day ") ); SERIAL.println( t_room_max_day);
   SERIAL.print(F( "T_night ") ); SERIAL.println( t_room_max_night);
  SERIAL.print(F( "kp ") ); SERIAL.println( kp);
  SERIAL.print(F( "kd ") ); SERIAL.println(kd );
  SERIAL.print(F( "stopdn ") ); SERIAL.println( t_stop_dn);
  SERIAL.print(F( "dfdelta ") ); SERIAL.println(defrost_delta ); 
  SERIAL.print(F( "minst ") ); SERIAL.println(minst );
  SERIAL.print(F( "tstdp ") ); SERIAL.println( t_stop_dp);
  SERIAL.print(F( "dnst ") ); SERIAL.println(negative_defrost_steps );
  SERIAL.print(F( "t_ret ") ); SERIAL.println(t_ret_max_day );
SERIAL.print(F( "eevtmt ") ); SERIAL.println(eev_timeout );

SERIAL.print(F( "eevper ") ); SERIAL.println(eev_period);
SERIAL.print(F( "eevlim1 ") ); SERIAL.println(eev_lim1);
SERIAL.print(F( "eevlim2 ") ); SERIAL.println(eev_lim2);
SERIAL.print(F( "MINmin ") ); SERIAL.println(cycle_minutes_minimum_limit);
SERIAL.print(F( "PW ") ); SERIAL.println(POWER);
SERIAL.print(F( "ekpx4 ") ); SERIAL.println(ekpx4);
SERIAL.print(F( "ekpx4m ") ); SERIAL.println(ekpx4m);
SERIAL.print(F( "Cfg ") ); SERIAL.println(conf_var);
SERIAL.print(F( "insulslab  T_RET  at -10 ") ); SERIAL.println(t_ret_max_at_minus10);
SERIAL.print(F( "adlay ") ); SERIAL.println(alarm_delay_min);
SERIAL.print(F( "hidwn ") ); SERIAL.println(t_hi_eev_down);
SERIAL.print(F( "hiup ") ); SERIAL.println(t_hi_eev_up);
SERIAL.print(F( "hidwnst ") ); SERIAL.println(hidwnst);
 SERIAL.print(F( "SH ") ); SERIAL.println(need_SH );
  SERIAL.print(F( "DSH ") ); SERIAL.println(need_DSH );
}


//  coeff_t_hi/127  byte correction_coef[6];////analogRead(a1) * correction_coef[1]/127;


float a_temp(byte pin_temp, int coeff_t_calib)   //a_temp(byte pin_temp)    //
{ float analog; byte T_SAMPLE_AVERAGE = 10; int beta = 3950;

  uint16_t aver = 0;
  for (uint8_t temp_i = 0; temp_i < T_SAMPLE_AVERAGE; temp_i++) {
    aver += analogRead(pin_temp);
    delay(10);
  }
  analog = (float)((aver / 10) * (coeff_t_calib / 1000.)); //( 127*T_SAMPLE_AVERAGE));//  * correction_coef[i] /127        SERIAL.print(analog, 10 );SERIAL.println(F(" ----------1"));
  analog = 1 / (1023.0f / analog - 1.0); //SERIAL.print(analog, 10 );SERIAL.println(F(" -----------2"));
  analog = (log(analog) / beta) + 1.0 / 298.15 ;//SERIAL.print(analog, 10 );SERIAL.println(F(" -----------3"));
  return (1.0 / analog - 273.15); //SERIAL.print(analog, 10 );SERIAL.println(F(" -----------4"));
  // Ð¿Ð¾Ð»ÑÑÐ¸ÑÑ ÑÐµÐ¼Ð¿ÐµÑÐ°ÑÑÑÑ Ð¸Ð· ÑÐ¸Ð³Ð½Ð°Ð» ÐÐ¦Ð (10 Ð±Ð¸Ñ, float)
  //   voltage=((float)aver / T_SAMPLE_AVERAGE)*0.00488;
  //   RT= (5-voltage)*10000/voltage;print_values
  //   a_temp=1/(1/tempBase+log(RT/10000)/beta)-273.15;
}
///:s_calib=215;
 

/// aatemp
void  a_temp_reading()
{  byte a_err_temp=0; byte error_temp = 0;
while(a_err_temp<10){ 
  t_hi = a_temp(A0, coeff_calib[0]); delay(100); // 14
  t_ret = a_temp(A1, coeff_calib[1]); delay(100); //15
  t_ul = a_temp(A2, coeff_calib[2]); delay(100); //16
  t_evap = a_temp(A3, coeff_calib[3]); delay(100); //17
  t_suct = a_temp(A6, coeff_calib[6]); delay(100); //20
  t_room =  a_temp(A7, coeff_calib[7]); delay(100); //21

  if (abs(t_ret) > 80 ) {
    error_temp = 1;
  }//  error_temp_count++;t_ret_err++;}
  if (abs(t_room) > 80) {
    error_temp = 2;
  }//  error_temp_count++;t_room_err++;}
  if (abs(t_ul) > 80) {
    error_temp = 3;
  }//  error_temp_count++;t_ul_err++;}
  if (abs(t_evap) > 80) {
    error_temp = 4;
  }// error_temp_count++;t_evap_err++;}
  if (abs(t_suct) > 95) {
    error_temp = 5;
  }// error_temp_count++;t_suct_err++;}
  if (abs(t_hi) > 120) {
    error_temp = 6;
  }// error_temp_count++;t_hi_err++;}

  if (error_temp == 0) { return;} else{a_err_temp++;}
   my_Delay(1000);  
  }
   SERIAL.print(F("ERR_T="));SERIAL.println(error_temp );error_temp_count++; send_serial_data();  //print_temp_errors();
    complete_stop(44);
}



////////. ssetup..................................................................................................

void setup(void) { 
  #ifdef NEWBOARD
on_pin_comp = 1;     
off_pin_comp = 0;
#endif
  #ifdef NEWBOARD_ALL_RELAYS_IS_STANDARD
on_pin_comp = 1;     
off_pin_comp = 0;
on_pin= 1;     
off_pin = 0;
#endif
  
  //  DDRC=B11111111;
  //step8_close(10); ///// Ð´Ð»Ñ eev
 // DDRD = B00011111; // Sets D3-D7 outputs
 // PORTD = B00011111; //D3-D7 HIGH
  pinMode(comp, OUTPUT); digitalWrite(comp, off_pin_comp); // comp_off(); // comp off
  pinMode(vent, OUTPUT); digitalWrite(vent, off_pin);
  pinMode(valve, OUTPUT);digitalWrite(valve, off_pin);
  pinMode(c_pump, OUTPUT); digitalWrite(c_pump, off_pin);
  pinMode(c_pump1, OUTPUT); digitalWrite(c_pump1, off_pin);
  pinMode(8, OUTPUT);pinMode(9, OUTPUT);pinMode(10, OUTPUT);pinMode(11, OUTPUT); //eev pins
  pinMode(my_led, OUTPUT);
   

   my_Delay(10);

  pinMode(pressostat_pin, INPUT_PULLUP );
  #ifdef THERMOSTAT_PIN
  pinMode(thermostat_pin, INPUT_PULLUP);
  #endif
 // attachInterrupt(0, pressostat_int, CHANGE); //  iint pressostat on d2


SERIAL.begin(9600);
SERIAL.print(F("...STARTUP.....REV- "));SERIAL.println(REVISION);
SERIAL.println(__DATE__); 
SERIAL.println(__TIME__);
 
 if (EEPROM.read(init_addr) != init_key) {
    EEPROM.update(init_addr, init_key);
    eeprom_init();
  }

  my_Delay(3000);

  eeprom_read(); startup_counter++; EEPROM.put(44, startup_counter);


//MCUSR = 0; 
#ifdef NANO328
wdt_enable(WDTO_8S); wdt_reset(); //////for wdt//wdt_disable();
#endif
#ifdef NANO4809
wdt_enable(WDT_PERIOD_8KCLK_gc); wdt_reset(); //////for wdt//wdt_disable();
#endif
  

   if (RTC.get) {
    setSyncProvider(RTC.get);
    setSyncInterval(60);
    SERIAL.println(F("RTC ok "));
  }

 fwinv=bitRead(conf_var,0);   SERIAL.print(F( "4WAY_INV= ") ); SERIAL.println(fwinv); 
 normdf=bitRead(conf_var,1);  SERIAL.print(F( "NORM_DEF= ") );SERIAL.println(normdf); 
 airair=bitRead(conf_var,2);   SERIAL.print(F( "AIR-AIR= ") );SERIAL.println(airair); 
 insslab=bitRead(conf_var,3);   SERIAL.print(F( "INSULSLAB= ") );SERIAL.println(insslab); 
 prsst=bitRead(conf_var,4);     SERIAL.print(F( "PRESSOSTAT= ") );SERIAL.println(prsst); 
prsst_flag=bitRead(conf_var,5);     SERIAL.print(F( "PRESSOSTAT_FLAG= ") );SERIAL.println(prsst_flag); 
err33_flag=bitRead(conf_var,6);     SERIAL.print(F( "ERR33_FLAG= ") );SERIAL.println(err33_flag); 
dp_flag=bitRead(conf_var,7);     SERIAL.print(F( "DP_FLAG= ") );SERIAL.println(dp_flag);

if(insslab==1&&airair==1){SERIAL.print(F( "airair is incompatible with insslab") );complete_stop(99);}

if(dp_flag==1){t_positive_defrost=15;}

 valve_off(); // valve off /////initial off!!!
  comp_off(); // comp off
  vent_off(); // vent off
  c_pump_off(); //// pump off
  c_pump1_off();
eev_init1(0,480);
 


  //////////////////////////////////////////////////////////////////

  // set the resolution to 11 bit per device
#ifdef DIGITAL_SENSORS
  sensors.begin();  my_Delay(1000);
  sensors.setResolution(at_ret, TEMPERATURE_PRECISION - 2);
  sensors.setResolution(at_room, TEMPERATURE_PRECISION - 1);
  sensors.setResolution(at_ul, TEMPERATURE_PRECISION - 2);
  sensors.setResolution(at_suct, TEMPERATURE_PRECISION); sensors.setResolution(at_evap, TEMPERATURE_PRECISION);
  sensors.setResolution(at_hi, TEMPERATURE_PRECISION - 2);
#endif

  read_print(); 
   
   // eev_init1(480,0);  
    main_loop();    
}






void eev_init1(int st1, int end1){ SERIAL.println( F("EEV RESET") ); 
 eev_reset_counter=millis();
 steps_do(st1,end1); steps_do(end1,nulst);
  eev_current_position = nulst;
  
}



unsigned long  last_read_stat_millis = millis();
void loop() {}
//unsigned long main_millis=0;
//////////////////// mmain begin
void main_loop(void) { 
  
  // boolean vent_state = 1; unsigned long vent_off_time_delta = const_delay00; unsigned long vent_off_time_delta1;
  while (1) {
    
     status_hp = 1; if (force_on_hours !=0) {status_hp = 9; } 
    SERIAL.println(F( "MAIN_LOOP ") );
   
    eev();      i++; my_Delay(3000); ///my_Delay(eev_period);
    blink(50, 20);

    protection();

    if (protect_flag == 1) { protect_flag = 0; i = 0;  status_hp = 1;     
      main_millis = millis();     relays();    }
      cycle_minutes = (millis() - main_millis) / 60000;
     
    // preheat_routine();
    blink(50, 5);   //  delta_t1 = t_ul - t_evap;
  
   //if((millis()-compressor_last_on_millis) > 600000 )

   if(millis()-compressor_last_on_millis > 900000) {
   
     if(millis()-defrost_millis> 240000){
    if(  (t_hi-t_evap)<20||(t_hi-t_suct)<20  ){err__counter++;complete_stop(22);}  //tltr     
    if( err33_flag==1&&( t_ret<t_evap+3 ||t_ret<t_suct+3 ||t_evap>t_ul+5||t_suct>t_ul+5)){err__counter++;complete_stop(33);}  //tltr  Czhu magik?
     }


     if(millis()-defrost_millis > 900000&&(t_evap < -5 || t_suct< -5 ))  {
                                                                    
    if(t_ul - t_evap>= defrost_delta || t_ul-t_suct>= defrost_delta ) { if (t_ul >= t_positive_defrost ) {defrost_positive();} else {defrost_negative();}    }  //////if (t_ul < t_positive_defrost )
        }

   if(millis()-defrost_millis > 86400000 && t_ul<7)  {defrost_negative(); }
   if(eev_current_position==STEPS&&err>7){eev_init1(0,480);}
   }
     //if(eev_current_position==minst&&err<-2){eev_init1(480,0);}
     
     
     //{delay(15000);}  } // reset for reinit eev
    blink(50, 10);
    if(flag_cpump1==1)  {   if(t_ret>31) {  c_pump1_on();}  if(t_ret<25){c_pump1_off();} }
     //if(t_ret>34) {  c_pump1_on();}  if(t_ret<32){c_pump1_off();}
  }
}

/////////////////////////////////////////////////////////////////////////////////////////////////////end of main loop
//
void read_print() {  read_1();  send_serial_data();}   //rread

void read_1() {

  if (timeStatus() == timeSet) {
    hours = hour();
    minutes = minute();
    
    if (hours >= hour22_hi_to_lo || hours < hour6_lo_to_hi) {
      
      tariff_hi = 0;
    } else {
      
      tariff_hi = 1;
    }
  }
  else {
    tariff_hi = 1;
    SERIAL.println(F("The time has not been set."));
    hours = 88;
    minutes = 88;
  }

  delay(200);

#ifdef  DIGITAL_SENSORS
  d_temp_reading();
#endif
#ifdef ANALOG_SENSORS
  a_temp_reading();
#endif

  
  //SERIAL.println(F("read...write"));
  //delta_t1 = t_ul - t_evap;

  ////////////////
  read1_stat_calc();
}


unsigned long comp_on_time =0;
void stat_calc(){
 
 if (compressor_flag == 1) {     comp_on_time += (millis() - last_read_stat_millis) ;   }
  uptime = uptime_eeprom + millis() / 60000; ///uptime in minutes
last_read_stat_millis = millis(); 

//SERIAL.print(F( "COMP_MILL=") );SERIAL.println(comp_on_time ); //tltrt_ret_max_day
}
/////////////////////////rread
void read1_stat_calc() { stat_calc();

//#if (INSULSLAB == 1)
 //t_ret_max_day1=t_ret_max_at_minus10-(t_ul+10)*t_ret_max_day/100.;
 //t_ret_max_day1=constrain(t_ret_max_day1,20,45);
 //SERIAL.print(F( "TEST ") );
 //#else
 //t_ret_max_day1=t_ret_max_day;
//#endif


if(insslab==1){t_ret_max_day1=t_ret_max_at_minus10-(t_ul+10)*t_ret_max_day/100.; t_ret_max_day1=constrain(t_ret_max_day1,20,45);}
 else{ t_ret_max_day1=t_ret_max_day;}

SERIAL.print(F( " T_RET_MAX= ") ); SERIAL.println(t_ret_max_day1);   //tltr


 static byte calc_i=0; calc_i++;
  if (tariff_hi == 0) 
  {         t_ret_max = t_ret_max_day1;      t_room_max = t_room_max_night; 


  if(eco>=0&&eco<20){    if(t_ul>=eco){ t_room_max = t_room_max_night; } else{ t_room_max = 15; }        }


    if (calc_i>10){    comp_on_night_time +=comp_on_time/1000.; calc_i=0;  comp_on_time=0;}
    //if (compressor_flag == 1) {     comp_on_night_time += (millis() - last_read_stat_millis) / 1000.;   }
  }

  if (tariff_hi == 1)
   {   t_room_max = t_room_max_day ;
   if (calc_i>10){    comp_on_day_time +=comp_on_time/1000.; calc_i=0;comp_on_time=0; }
   //if (compressor_flag == 1) {comp_on_day_time = comp_on_day_time+(millis() - last_read_stat_millis) / 1000.;}
    if (t_ul >= 10) {    t_ret_max = t_ret_max_day1 ;    } else {        t_ret_max = t_ret_max_day;    }
  }
 
//t_room_max=ROOM_TMAX; //tltr
SERIAL.print(F( "DAY=") );SERIAL.println(comp_on_day_time );  //tltr
SERIAL.print(F( "NIGHT=") ); SERIAL.println(comp_on_night_time );//tltr
     
 eeprom_every_hour_save();    
     
      #ifdef THERMOSTAT_PIN
      if(digitalRead(thermostat_pin)==1){return;} else{t_room_max=ROOM_TMAX;}
      #endif
}

////////////////



void eeprom_every_hour_save() {
  static unsigned long eeprom_millis_save_counter = 0;

  if (millis() - eeprom_millis_save_counter > 3600000)  {
    eeprom_millis_save_counter = millis();
    eeprom_save();
  }
}

void  eeprom_save() {
  EEPROM.put(24, comp_on_day_time  ); EEPROM.put(28, comp_on_night_time );
  EEPROM.put(32, defrost_pos_count);  EEPROM.put(34, defrost_neg_count); EEPROM.put(38, error_temp_count);
  EEPROM.put(20, uptime ); EEPROM.get(20, uptime );
  SERIAL.print(F( "UPT") ); SERIAL.println(uptime );
  SERIAL.print(F( "DAY") ); SERIAL.println(comp_on_day_time );
  SERIAL.print(F( "NGT") ); SERIAL.println(comp_on_night_time );
  SERIAL.print(F( "DFP") ); SERIAL.println(defrost_pos_count);
  SERIAL.print(F( "DFN") ); SERIAL.println(defrost_neg_count);

}


/////////////////////////////////////////////////////////////////////////////////////////////////////// ddef

void defrost_positive() {
  status_hp = 2;
  i = 0;  defrost_pos_count++; comp_off(); c_pump1_off(); my_Delay(2000);
  vent_on(); SERIAL.println(F( "DP")); my_Delay(10000); read_print(); my_Delay(10000);
//#ifdef VALVE_4WAY
 // valve_off();///vvv
//#endif
 //if  (fwinv==0){      valve_off();     }
  //c_pump_off();


  while (t_evap < ((float)t_stop_dp / 10) || i < 40) {
    SERIAL.print(F(" TSTDP "));   SERIAL.println (t_stop_dp) ;  SERIAL.println(F( "DP") );
    i++; read_print();  blink(100, 4);
    blink(100, 2); if (i > 60 ) {
      defrost_negative();
      return;
    }
    my_Delay(2000);
  }


//#ifdef VALVE_4WAY
 // valve_on();///vvv
//#endif

 if  (fwinv==0){ valve_on();     }
//#ifdef VALVE_4WAY_INV
 // valve_on();  my_Delay(5000);  valve_off(); ///vvv
//#endif
  eev_runToNewPosition(nulst); comp_on(); c_pump_on();defrost_millis = millis(); i = 0;status_hp = 0;
} // reset counter // comp on end of defrost

/////////////////////////////////////////////////////////////////////////////////////////////////////// def nneg


///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////ddefr




void defrost_negative() {       
  
   status_hp = 3;
  c_pump_on(); c_pump1_off(); i = 0; defrost_neg_count++;   read_print();  
if(normdf==1)  {                             //#if (NORM_4WAY_DEFROST==1)
   comp_off();  
  while ( i < 20) {vent_on();
    i++; SERIAL.println(F( "BLOW_NG") );
    my_Delay(const_delay);  /// wait to warm up isp by blower
    read_print();
  }
}//#endif   



vent_off();

 if  (fwinv==0){ valve_off();     }
  else{    valve_on();    }

 eev_runToNewPosition(negative_defrost_steps);
 if(airair==1){c_pump_off();c_pump1_off();} 



     comp_on();
    

     i = 0;
     while (t_evap < t_stop_dn || i<5) {        SERIAL.println(F( "DN") );    i++;  
    if (i > 250) { err__counter++;   complete_stop(11);    }///// if can not then stop!!!!
    protection();  if (protect_flag == 1) { return;}
      my_Delay(const_delay);   //////// nnnnneg
  }
 if(normdf==1) { comp_off(); my_Delay(15000); } 
 
 if  (fwinv==0){ valve_on();    }
 else          { valve_off();   }


   comp_on();
   my_Delay(10000);

   eev_runToNewPosition(nulst );
   c_pump_on();   vent_on();  
   read_print();//// start heating
if(flag_cpump==0)  {c_pump_off();}  
      i = 0; defrost_millis = millis(); status_hp = 0;
 
}



/////////////////////////////////////////////////////////////////////////////////////////////////////// def neg




//void(* resetFunc) (void)=0;
void complete_stop(int ii) {force_on_hours = 0;   SERIAL.print(F( "C_stop____________") );    //ccomp  sstop
  status_hp = ii;  i = 0; comp_off();  vent_off(); valve_off(); c_pump_off();c_pump1_off();//////////////////////////////////// if something goes wrong
  
  //read_print();     possible recursive call
  //send_serial_data();
    eeprom_save();  
  
     
  while (1) {
    i++;
     if (i > 100 && (ii==33||ii==22||i==11)) {SERIAL.print(F( "C1_stop timeout") );      break;    } 
    if (i > 600 && ii!=88) {SERIAL.print(F( "C_stop timeout") );      break;    } 
    if (force_on_hours !=0) {SERIAL.print(F( "Force start") );      break;    } 
    SERIAL.print(F( "STOP-") );
    SERIAL.println(ii);
    //read_print();
    send_serial_data();
    my_Delay(5000);
  }
  delay(15000); //resetFunc();
}

////////////////////////////////////////////////////////////////////////////// protection

void protection() { protection_prot(); protection_wait();}

//boolean force_on_hours=0;
//void pressostat_int(){presostat_flag = 1; }  //iint   complete_stop(77);
boolean force_protection_flag=0;
void protection_prot() {//status_hp=0; //pprotection(
  blink(100, 3);  SERIAL.println(F("  prot_")); SERIAL.println(F(" ")); //int prot_ii = 0;
  

//EEPROM.read(68, presostat_flag);
if(prsst_flag==1&&presostat_flag==1) {complete_stop(77);}  

        if(prsst==0)    
        {if (digitalRead(pressostat_pin) == 1){presostat_flag = 1; err__counter++;    EEPROM.put(42, err__counter);EEPROM.put(68, presostat_flag);complete_stop(77);} } // prsst Olya

    else{if (digitalRead(pressostat_pin) == 0){presostat_flag = 1; err__counter++;    EEPROM.put(42, err__counter);EEPROM.put(68, presostat_flag);complete_stop(77);}}


  

if (force_on_hours !=0 ) { 
    SERIAL.print(begin_plus_force_on_minutes - millis() / 60000); SERIAL.println(F( "  FORCE") );
    if  (  (begin_plus_force_on_minutes < millis() / 60000)||(begin_plus_force_on_minutes - millis() / 60000)>500) {  force_on_hours = 0;   }  // workaround millis overflow
  }


       
  
  do {  read_print();
    //prot_ii++;       
     
    alarm11 = 0;
    //if (t_room >= t_room_max && turn_on == 1) {      alarm11 = 1;status_hp = 4;    }
    if (t_room >= t_room_max&&(status_hp !=3||status_hp !=2)){
    if (protect_flag == 1||cycle_minutes > cycle_minutes_minimum_limit||force_on_hours == 0||hours == 6) { alarm11 = 1;status_hp = 4; }//for correct test t room by first cycle after turn on
    //if ( cycle_minutes > cycle_minutes_minimum_limit ) {alarm11 = 1;status_hp = 4;}
    //if (hours == 6 ) {      alarm11 = 1;status_hp = 4;    }  
     } // to end defrost 

if (force_on_hours !=0 ) {  alarm11 = 0 ; } 

if (t_ret >= t_ret_max||t_ret>47) {force_protection_flag=1;
      alarm11 = 2;status_hp = 5;
    } 
    if (t_hi > t_hi_max) { force_protection_flag=1;
      alarm11 = 3;status_hp = 6;
    }
     if (t_evap < t_evap_min) { force_protection_flag=1;
      alarm11 = 8;status_hp = 7;
    }

  // #if (INSULSLAB == 1) 
    


//#if (INSULSLAB == 1)
//if (cycle_minutes < cycle_minutes_minimum_limit && alarm11 != 3 && alarm11 != 1 && t_ret<40&&tariff_hi == 0){  alarm11 = 0 ; }  //insulslab 
//#endif

if(insslab==1)
{if (cycle_minutes < cycle_minutes_minimum_limit && alarm11 != 3 && alarm11 != 1 && t_ret<40&&tariff_hi == 0){  alarm11 = 0 ; }   }


//if (alarm11 != 0) {      alarm1 = 1;    } else {      alarm1 = 0;    }
//if (alarm1 == 1)    { protect_flag = 1; force_on_hours = 0;
    

    if (alarm11 != 0)    { protect_flag = 1; // force_on_hours = 0;
      comp_off(); 
     my_Delay(2000);
     c_pump_off();c_pump1_off(); vent_off();  valve_off();  
     // if (t_ul >= t_positive_defrost && t_ul<7 && alarm11 == 1 ) {  defrost_positive();   }
         SERIAL.print(F( "STATUS-") ); SERIAL.println(status_hp);
        /// protection flag for main loop
    } 

   my_Delay(200);
  }while (alarm11 != 0);
  
   
  my_Delay(100);
}
void protection_wait(){  int alarm_delay1=alarm_delay;



if (protect_flag == 1&& millis()>100000){ i=0; /// for first start
uint32_t prot_wait_millis=millis();

while (protect_flag == 1) {
        if(millis()-prot_wait_millis>=alarm_delay_min*60000) {          break;        } 
        if (force_on_hours !=0&&force_protection_flag!=1) {          break;        }  
        if (hours==22&&minutes<15){          break;        }
           SERIAL.print( alarm_delay_min - (millis()-prot_wait_millis)/60000 );     SERIAL.print(F( "  - PR_Dlay-") ); //SERIAL.println(status_hp);  -alarm_delay_min
        //blink(200, 10);
        read_print();
        if (t_room >= t_room_max ) {      protection_prot(); i=0; } 
        my_Delay(const_delay);
      };

}
force_protection_flag=0;
}

///////////////////////////////////////wwdt_res
void my_wdtreset(){wdt_reset();  digitalWrite(my_led, 1);  delay(1); digitalWrite(my_led, 0); }

////////////////////////////////////////////////////////////mmy ddelay with blink dddel
void my_Delay(unsigned long td) { 
  if (td<1000){delay(td-2); my_wdtreset();return;}
  int i_count = td/1000;  
while (i_count>0){    my_wdtreset();   // SERIAL.println(i_count );

byte i_delay=1;

  while(i_delay<=30){i_delay++; digitalWrite(my_led, 1);    delay(1);    digitalWrite(my_led, 0);    delay(32);} // this is one second
       i_count--; 
}
}
///mmy_Delay

void my_Delay1(unsigned long td) {
  int i_count = 0;
  const  unsigned long time1 = millis();

  do {
    i_count++;
    my_wdtreset();
    //if(digitalRead(pressostat_pin)==0){SERIAL.println(F( "DBGMSG") );return; }
    if (i_count > 20000) {
      err__counter++;
      EEPROM.put(42, err__counter);
      SERIAL.println(F( "----------") );
      //eeprom_save();
      delay(15000);
     // return;
    }
    //in_Click.timestamp_system = millis();
    //in_Click.state_hard= !digitalRead(8);
    //test.read(in_Click);
    //if(on_flag==1){ in_Click.timestamp_system = millis();in_Click.state_hard= !digitalRead(8);test.read(in_Click);}

    //if (test.event_press_short() == 1) {print_u8x8(0,0, "RESET POWER PLZ");}

    //if (test.event_press_short() == 1) {print_clear(); print_u8x8(0,0, "ON"); if(turn_on==0){turn_on=1;} return;} delay(1);
    //if (test.event_press_long () == 1) {print_u8x8(0,0, "OFF "); delay(500);turn_on=0; complete_stop(88); delay(100); }
    digitalWrite(my_led, 1);
    delay(3);
    digitalWrite(my_led, 0);
    delay(1);
  } //// turnung off

  while (abs(millis() - time1) < td);
}


////////////////////////////////////////////////////////////////////////////////////////////// when no oled bblink function
void blink(int freq, int code ) {;}

void blink1(int freq, int code ) {
  freq = int(freq / 2); int blink_counter = 0;

  do {
    blink_counter++;
    digitalWrite(my_led, 1); // turn the LED on (HIGH is the voltage level)
    my_Delay(freq); // wait for a second
    digitalWrite(my_led, 0); // turn the LED off by making the voltage LOW
    my_Delay(freq);
  } while (blink_counter < code + 1);
}

boolean flag_c_pump, flag_c_pump1, flag_vent, flag_4way;
///////////////////////////////////////////////////////////////////////////
void c_pump_on() {  // cc_p
  flag_c_pump = 1;
  my_Delay(1000);
  digitalWrite(c_pump, on_pin);SERIAL.println(F( "C_PUMP ON") );
}
void c_pump_off() {
  flag_c_pump = 0;
  digitalWrite(c_pump, off_pin);SERIAL.println(F( "C_PUMP OFF") );
}

void c_pump1_on() {  // cc_p
  flag_c_pump1 = 1;
  my_Delay(1000);
  digitalWrite(c_pump1, on_pin);SERIAL.println(F( "C_PUMP1 ON") );
}

void c_pump1_off() {
  flag_c_pump1 = 0;
  digitalWrite(c_pump1, off_pin);SERIAL.println(F( "C_PUMP1 OFF") );
}

void vent_off() {
  flag_vent = 0;
  digitalWrite(vent, off_pin);
  SERIAL.println(F( "VENT OFF") );
}
void vent_on() {     ///vvent
  flag_vent = 1;
  my_Delay(1000);
  digitalWrite(vent, on_pin);
  SERIAL.println(F( "VENT ON") );
}
void valve_off() {      ///vvalve
  flag_4way = 0;
  digitalWrite(valve, off_pin);
  SERIAL.println(F( "V4 OFF") );my_Delay(1000);
}
void valve_on() {
  flag_4way = 1;
  digitalWrite(valve, on_pin);
  SERIAL.println(F( "V4 ON") );my_Delay(1000);
}


//ccomp
void comp_off() {

  if (compressor_flag == 1) {

    digitalWrite(comp, off_pin_comp); compressor_flag = 0; hours_comp_off = hours; minutes_comp_off = minutes;
    //comp_on_last_cycle = (millis() - compressor_last_on_millis) / 60000; my_Delay(1000);
    SERIAL.println(F( "COMP OFF") );
  }
}
void comp_on() {
  if (compressor_flag == 0) {

   digitalWrite(valve, off_pin);  my_Delay(5000); 
   digitalWrite(valve, on_pin);  my_Delay(5000);
    
   if(flag_4way == 0){ digitalWrite(valve, off_pin);}    else{ digitalWrite(valve, on_pin);}

    my_Delay(5000); digitalWrite(comp, on_pin_comp);
    compressor_last_on_millis = millis();
    compressor_flag = 1;
    hours_comp_on = hours; minutes_comp_on = minutes;
    my_Delay(100);SERIAL.println(F( "COMP ON") );
  }
}


#define TIMEOUT 100     // ÑÐ°Ð¹Ð¼Ð°ÑÑ Ð² Ð¼Ð¸Ð»Ð»Ð¸ÑÐµÐºÑÐ½Ð´Ð°Ñ Ð½Ð° Ð¾ÑÑÐ°Ð±Ð¾ÑÐºÑ Ð½ÐµÐ¿ÑÐ°Ð²Ð¸Ð»ÑÐ½Ð¾ Ð¿Ð¾ÑÐ»Ð°Ð½Ð½ÑÑ Ð´Ð°Ð½Ð½ÑÑ
//byte hours_set = 25, minutes_set = 66, temp_set = 33;
//int  set_nulst = 1002,  set_st = 1004, set_kp = 511, set_kd = 511, 
//set_ki = 511, eprom_addr = 1024, set_negative_defrost_steps = 511;//set_eev_timeout=600 ;
//unsigned long  intValue, eprom_data = 1;
char header;
boolean  startParse;
byte recievedFlag;
unsigned long parseTime;

//pparse

#define packetsize 20
void parse2() 
{
 // hours_set = 25, minutes_set = 66, temp_set = 33;
  //set_nulst = 1002, set_st = 1003,  set_kp = 511, set_kd = 511, set_ki = 511, set_negative_defrost_steps = 511, 
 // eprom_addr = 1024;

  const char s_temp[] = "s_temp=";
  const char s_hour[] = "s_hour=";
  const char s_min[] = "s_min=";
  const char s_nulst[] = "s_nulst=";
  const char s_minst[] = "s_minst=";
  const char s_Steps[] = "s_Steps=";   //// if (intValue==500){flag_eev_fix_on_nulst=1; if (intValue==501){flag_eev_fix_on_nulst=0
  const char s_kp[] = "s_kp=";
  const char s_kd[] = "s_kd=";
  const char s_stopdn[] = "s_stopdn=";
  const char s_dfdelta[] = "s_dfdelta=";
  const char s_force[] = "s_force=";    //s_force=3  means 3 hour force
  const char s_Pwr[] = "s_Pwr=";    //force reset
  const char s_cstop[] = "s_cstop=";
  const char s_init[] = "s_init=";   // reset init=1    eprom init =22   steps init =33
  const char s_SH[] = "s_SH=";       // s_SH=15 means need SH=1.5  AND  if you need SH=-1.5 type: s_SH=315  s_SH=500 forbid SH control
  const char s_DSH[] = "s_DSH=";    // discharge superheat s_DSH=0 switch to SH control
  const char s_tnight[] = "s_tnight=";
  const char s_dfng[] = "s_dfng=";   // 1 force defrost negative    2 pozitive
  const char s_tstdp[] = "s_tstdp=";  // t stop dp
  const char s_calib[] = "s_calib="; // calibration thermistors s_calib=210 means  calibration at 21c for t_hi; s_calib=1220  means  calibration at 22c for t_ret; s_calib=9210 all sensors at 21c
  const char s_ekpx4[] = "s_ekpx4="; /// err for kp x 4
  const char s_ekpx4m[] = "s_ekpx4m="; /// err for kp x 4 minus You have to type without MINUS
  const char s_dnst[] = "s_dnst=";  // def neg steps
  const char s_rstprst[] = "s_rstprst="; // reset pressostat flag
  const char s_4wsw[] = "s_4wsw="; // to fill freon
  const char s_tret[] = "s_tret=";   // t_ret_max
  const char s_eco[] = "s_eco="; 
  const char s_eevtmt[] = "s_eevtmt=";  //eev timeout 120 sec
   const char s_eevper[] = "s_eevper=";  //eev  period in millisintValue
   const char s_eevlim1[] = "s_eevlim1=";  //eev  
   const char s_eevlim2[] = "s_eevlim2=";  //eev  if(err>=eev_err){constrain_steps=eev_lim2;}
   const char s_hidwn[] = "s_hidwn=";  //t_hi = 90  for  unconditional opening eev 
   const char s_hiup[] = "s_hiup=";  //t_hi = 54  for  unconditional closing eev 
   const char s_hidwnst[] = "s_hidwnst=";  //steps for  unconditional opening eev 
   const char s_minmin[] = "s_minmin="; // min cycle minutes
   const char s_insulslab[] = "s_insulslab=";// t_ret_max for insulslab at t_ul=-10
   const char s_adlay[] = "s_adlay="; // coeff for  alarm pause calc  INSULSLAB
   const char s_PW[] = "s_PW="; // power
   const char s_Cfg[] = "s_Cfg="; // config var
   const char s_v[] = "s_v=";// c_pump1_on
  boolean start_parse = 0, endof_packet = 0;  byte eq_index = 0, index_endpacket = 0; int intValue = 0; //unsigned long uart_t=millis();

  char uart_value[packetsize - 7] = "0"; strcpy(uart_value, "");
  char in_uart[packetsize] = "0"; strcpy(in_uart, "");
  byte parse_i = 0;



  while (SERIAL.available() > 0 && parse_i < packetsize) {
    delay(5); char c = SERIAL.read();
    if (c == ':') {
      start_parse = 1;
      continue;
    }
    if (start_parse == 1) {
      if (c == ';') {
        start_parse = 0;
        endof_packet = 1;
        index_endpacket = parse_i;
        break;
      }

      in_uart[parse_i] = c; // SERIAL.print(i);SERIAL.println(in_uart[i]);

      parse_i++;
    }
  }

  if (endof_packet == 1) {

   // byte parse_ii = 0;
    //while(ii<packetsize){ SERIAL.print(in_uart[ii]);ii++;}SERIAL.print(" ");

    eq_index = strchr(in_uart, '=') - &in_uart[0]; //  index of "="
    //SERIAL.println(eq_index);SERIAL.println(" eq ");
    //pgm_read_byte(&data[i])

    if (!strncmp(s_temp, in_uart, eq_index + 1 )) {      recievedFlag = 1;
     
    }

    if (!strncmp(s_hour, in_uart, eq_index + 1 )) {           recievedFlag = 2;
      
    }

    if (!strncmp(s_min, in_uart, eq_index + 1 )) {      recievedFlag = 3 ;
       
    }
    if (!strncmp(s_nulst, in_uart, eq_index + 1 )) {      recievedFlag = 4  ;
     
    }
    if (!strncmp(s_Steps, in_uart, eq_index + 1 )) {      recievedFlag = 5 ;
     
    }
    if (!strncmp(s_kp, in_uart, eq_index + 1 )) {      recievedFlag = 6 ;
      
    }
       
    if (!strncmp(s_kd, in_uart, eq_index + 1 )) {      recievedFlag =  7;
      
    }

    if (!strncmp(s_adlay, in_uart, eq_index + 1 )) {       recievedFlag = 8 ;
       
    }

    if (!strncmp(s_stopdn, in_uart, eq_index + 1 )) {      recievedFlag = 9  ;
    }
    if (!strncmp(s_dfdelta, in_uart, eq_index + 1 )) {      recievedFlag = 10  ;
    }
    if (!strncmp(s_force, in_uart, eq_index + 1 )) {      recievedFlag = 11 ;     
     
    }
    if (!strncmp(s_Pwr, in_uart, eq_index + 1 )) {      recievedFlag = 12 ;
    }
    if (!strncmp(s_cstop, in_uart, eq_index + 1 )) {      recievedFlag = 13 ;        complete_stop(88);
        
    }
    if (!strncmp(s_init, in_uart, eq_index + 1 )) {      recievedFlag = 14 ;
    }
    if (!strncmp(s_SH, in_uart, eq_index + 1 )) {      recievedFlag = 15 ;
    }
    if (!strncmp(s_tnight, in_uart, eq_index + 1 )) {      recievedFlag = 16 ;
    }
    if (!strncmp(s_dfng, in_uart, eq_index + 1 )) {  recievedFlag = 17 ;       
       
        
    }
    if (!strncmp( s_minst, in_uart, eq_index + 1 )) {      recievedFlag = 18 ;
    }
    if (!strncmp( s_tstdp, in_uart, eq_index + 1 )) {      recievedFlag = 19 ;
    }
    if (!strncmp( s_calib, in_uart, eq_index + 1 )) {      recievedFlag = 20 ;
    }
    if (!strncmp( s_ekpx4, in_uart, eq_index + 1 )) {      recievedFlag = 21 ;        // :s_ekpx4=5;
        
    }
    
    if (!strncmp( s_dnst, in_uart, eq_index + 1 )) {      recievedFlag = 22 ;
    }
    if (!strncmp( s_rstprst, in_uart, eq_index + 1 )) {      recievedFlag = 23 ;presostat_flag = 0;  EEPROM.put(68, presostat_flag); delay(10000);
    }
    if (!strncmp(s_4wsw, in_uart, eq_index + 1 )) {      recievedFlag = 24 ;  
      if (flag_4way == 0){valve_on(); my_Delay(180000);valve_off();}
        else{valve_off(); my_Delay(180000);valve_on();}
    }
    if (!strncmp(s_tret, in_uart, eq_index + 1 )) {      recievedFlag = 25 ;
    }
    if (!strncmp(s_eco, in_uart, eq_index + 1 )) {      recievedFlag = 26 ;
    }
if (!strncmp(s_eevtmt, in_uart, eq_index + 1 )) {      recievedFlag = 27 ;
    }

if (!strncmp(s_hidwn, in_uart, eq_index + 1 )) { recievedFlag = 28 ;
   
     
    }
    if (!strncmp(s_eevper, in_uart, eq_index + 1 )) {      recievedFlag = 29 ;
    }
    if (!strncmp(s_eevlim1, in_uart, eq_index + 1 )) {      recievedFlag = 30 ;
    }
    if (!strncmp(s_eevlim2, in_uart, eq_index + 1 )) {      recievedFlag = 31 ;
    }
    if (!strncmp(s_hidwnst, in_uart, eq_index + 1 )) {    recievedFlag = 32 ;
        
      
    }
    if (!strncmp(s_minmin, in_uart, eq_index + 1 )) {      recievedFlag = 33 ;
    }
    if (!strncmp(s_insulslab, in_uart, eq_index + 1 )) {      recievedFlag = 34 ;
    }
    if (!strncmp(s_PW, in_uart, eq_index + 1 )) {      recievedFlag = 35 ;
    }

    if (!strncmp(s_Cfg, in_uart, eq_index + 1 )) {      recievedFlag = 36 ;

    }

    if (!strncmp( s_ekpx4m, in_uart, eq_index + 1 )) {      recievedFlag = 37 ;        
    }
    if (!strncmp(s_DSH, in_uart, eq_index + 1 )) {      recievedFlag = 38 ;    }
    if (!strncmp(s_hiup, in_uart, eq_index + 1 )) {      recievedFlag = 39 ;    }
   if (!strncmp(s_v, in_uart, eq_index + 1 )) {      recievedFlag = 40 ;    } 
    //byte index_compare=0;full_eev_init1(480,0)
    //while( t_room[index_compare]==in_uart[index_compare]  ){  if (index_compare==eq_index){  SERIAL.print("  match ");  SERIAL.println(in_uart); recievedFlag=1; break; } index_compare++; }
    //index_compare=0;
    //while( t_hi[index_compare]==in_uart[index_compare]  ){  if (index_compare==eq_index){    SERIAL.println(in_uart); recievedFlag=2; break; } index_compare++; }


    byte index_compare = 0;
    if (recievedFlag != 0) {
      index_compare = (eq_index + 1);  while (index_compare < index_endpacket)
      { uart_value[index_compare - (eq_index + 1)] = in_uart[index_compare];

        if ( isDigit(uart_value[index_compare - (eq_index + 1)])) {            // ÐµÑÐ»Ð¸ Ð¿ÑÐ¸ÑÐ¾Ð´Ð¸Ñ Ð¦ÐÐ¤Ð Ð
          intValue = intValue * 10 + (uart_value[index_compare - (eq_index + 1)] - '0');
        }
        index_compare++;
      }
    }




    SERIAL.print(recievedFlag); SERIAL.print(" = "); SERIAL.println(intValue);
//ssv
    switch (recievedFlag) {                       // ÑÐ°ÑÐºÐ¸Ð´ÑÐ²Ð°ÐµÐ¼ Ð¿Ð¾ Ð¿ÐµÑÐµÐ¼ÐµÐ½Ð½ÑÐ¼
      case 2:           
      hours= constrain(intValue, 0, 23 );
      setTime(hours, 0, 0, 7, 1, 2023);
      RTC.set(now());
      //print_res(hours);
       

        break;
      case 3:                             // ÐµÑÐ»Ð¸ Ð·Ð°Ð³Ð¾Ð»Ð¾Ð²Ð¾Ðº b, Ð¸ ÑÐ°Ðº Ð´Ð°Ð»ÐµÐµ
       hours = hour();
      minutes= constrain(intValue, 0, 59 );
      setTime(hours, minutes, 0, 10, 1, 2024);
      RTC.set(now()); 
      //print_res(minutes); 

        break;
      case 1:
        t_room_max_day = constrain(intValue, 5, ROOM_TMAX );
      EEPROM.put(16, t_room_max_day); 
      //print_res(t_room_max_day);
        break;
      case 4:
        nulst = constrain(intValue, minst, 480 );
      EEPROM.put(0, nulst);
      eev_manual_flag = 0;
      //print_res(nulst);
       
        break;

        case 5:
        
        if (intValue==500){flag_eev_fix_on_nulst=1;EEPROM.put(100, flag_eev_fix_on_nulst);eev_runToNewPosition(nulst);break;}
        if (intValue==501){flag_eev_fix_on_nulst=0;EEPROM.put(100, flag_eev_fix_on_nulst);eev_runToNewPosition(nulst);break;}
      eev_manual_flag = 1;
      st = constrain(intValue, -481, 480 );
      eev_runToNewPosition(st);
      //print_res(st);
        break;

      case 6:
      kp = constrain(intValue, 0, 150 );
      EEPROM.put(2, kp);
      eev_manual_flag = 0;
      //print_res(kp);
       
        break;
      case 7:
       kd = constrain(intValue, 0, 150 );
      EEPROM.put(4, kd);
      eev_manual_flag = 0;
      //print_res(kd);
        break;

       case 8:
  alarm_delay_min = constrain(intValue, 1, 120 );EEPROM.put(94, alarm_delay_min);//print_res(alarm_delay_min);
     break;

      case 9:
              t_stop_dn = constrain(intValue, 1, 40 );EEPROM.put(8, t_stop_dn);//print_res(t_stop_dn);
      break;

      case 10:
        defrost_delta = constrain(intValue, 1, 25 );EEPROM.put(40, defrost_delta);//print_res(defrost_delta);
        
        break;
      
        
        
      case 11:
       status_hp = 9;    
     force_on_hours= constrain(intValue, 1, 8 ); begin_plus_force_on_minutes = force_on_hours*60 + millis() / 60000; SERIAL.println(F( "force cycle") );
        break;

      case 12:
        delay(15000);
        break;

 case 14:
       if (intValue==1) { delay(15000);}
       if (intValue==22) { eeprom_init();}
       if (intValue==33) { eev_init1(480,0);}
        break;
      

      case 15:
     if (intValue==500){need_SH = 200;EEPROM.put(46, need_SH);eev_manual_flag = 0;break; }
      if (intValue>300){intValue=-intValue+300;} 
      need_SH = constrain(intValue, -40, 60);
      EEPROM.put(46, need_SH);
      eev_manual_flag = 0;
       break;

      case 16:
             t_room_max_night = constrain(intValue, 10, ROOM_TMAX );
      EEPROM.put(48, t_room_max_night);//print_res(t_room_max_night);
                  break;
     

     case 17:
if (intValue==1){ SERIAL.print(F( "DFNG") );    defrost_negative(); }
else{SERIAL.print(F( "DFPZ") );    defrost_positive();}
 break;

      case 18:
        minst = constrain(intValue, 10, 150 );
      EEPROM.put(50, minst);//print_res(minst);
      eev_manual_flag = 0;
       break;

      case 19:
     t_stop_dp = constrain(intValue, 0, 50 );
      EEPROM.put(52, t_stop_dp);//print_res(t_stop_dp);
        break;

      case 20:
       //#ifdef CALIBRATION
       calibr(intValue);
        //#endif
        break;

      case 21:
      ekpx4=constrain(intValue, 0, 8 ); EEPROM.put(86, ekpx4);
    
      break;

      case 22:
      negative_defrost_steps = constrain(intValue,minst,480); EEPROM.put(66, negative_defrost_steps);//print_res(negative_defrost_steps);
        break;

      
      
        case 25:
        //t_ret_max_day=constrain(intValue,20,50); EEPROM.put(70, t_ret_max_day);
       // #if (INSULSLAB == 1)
       ///  t_ret_max_day=constrain(intValue,0,100); EEPROM.put(70, t_ret_max_day);//print_res(t_ret_max_day);
        //  #else
        // t_ret_max_day=constrain(intValue,20,45); EEPROM.put(70, t_ret_max_day);//print_res(t_ret_max_day);
         // #endif

       if(insslab==1){t_ret_max_day=constrain(intValue,0,100); EEPROM.put(70, t_ret_max_day);}
       else{ t_ret_max_day=constrain(intValue,20,45); EEPROM.put(70, t_ret_max_day);}
       
       
        break;

         case 26:
         //if(intValue==100){}
        eco=constrain(intValue, 0, 20 ); 
        
        break;

        case 27:
       eev_timeout=constrain(intValue, 40, 600 ); EEPROM.put(72, eev_timeout);
      
        break;

        case 28:
        t_hi_eev_down=constrain(intValue, 40, 95); EEPROM.put(74, t_hi_eev_down); 
        break;
       
        case 29:
        eev_period=constrain(intValue, 1000, 40000); EEPROM.put(76, eev_period);
      
        break;
       case 30:
        eev_lim1=constrain(intValue, 1, 10); EEPROM.put(78, eev_lim1);
      
        break;
        case 31:
        eev_lim2=constrain(intValue, 3, 20); EEPROM.put(80, eev_lim2);
       //print_values();
        break;
        case 32:
        hidwnst=constrain(intValue, 0, 7); EEPROM.put(96, hidwnst);//print_res(hidwnst);
       break;
       case 33:
        cycle_minutes_minimum_limit=constrain(intValue, 15, 180); EEPROM.put(82, cycle_minutes_minimum_limit);
     
        break;
        case 34:
         t_ret_max_at_minus10 = constrain(intValue, 25, 50);  //insulslab
         EEPROM.put(92, t_ret_max_at_minus10);
      break;
       case 35:
        POWER=constrain(intValue, 1000, 6000); EEPROM.put(84, POWER);
      
        break;
        
       case 36:
        conf_var=constrain(intValue, 0, 65535); EEPROM.put(88, conf_var);delay(1000);
   fwinv=bitRead(conf_var,0);   SERIAL.print(F( "4WAY_INV= ") ); SERIAL.println(fwinv); 
   normdf=bitRead(conf_var,1);  SERIAL.print(F( "NORM_DEF= ") );SERIAL.println(normdf); 
   airair=bitRead(conf_var,2);   SERIAL.print(F( "AIR-AIR= ") );SERIAL.println(airair); 
   insslab=bitRead(conf_var,3);   SERIAL.print(F( "INSULSLAB= ") );SERIAL.println(insslab); 
   prsst=bitRead(conf_var,4);     SERIAL.print(F( "PRESSOSTAT= ") );SERIAL.println(prsst); 
   prsst_flag=bitRead(conf_var,5);     SERIAL.print(F( "PRESSOSTAT_FLAG= ") );SERIAL.println(prsst_flag); 
       
        break;
      case 37:
      intValue=-intValue; ekpx4m=constrain(intValue,-6 ,0 ); EEPROM.put(90, ekpx4m);
      
      break;
      case 38:
      if(intValue==0){need_DSH =0;EEPROM.put(98, need_DSH);eev_manual_flag = 0;break;}
      need_DSH = constrain(intValue, 15, 60);
      EEPROM.put(98, need_DSH);
      eev_manual_flag = 0;
       break;


case 39:
     // if(intValue==0){need_DSH =0;EEPROM.put(98, need_DSH);eev_manual_flag = 0;break;}
      t_hi_eev_up = constrain(intValue, 20, 70);
     EEPROM.put(102, t_hi_eev_up);
     
       break;

case 40:
      if(intValue==1){c_pump1_on();}
      if(intValue==0){c_pump1_off();}
      if(intValue==3){c_pump_off();flag_cpump=0;c_pump1_on();}
      if(intValue==4){ flag_cpump1=1;     if(t_ret>30) {  c_pump1_on();}}
       break;



    }


    // recievedFlag=0;
  }
}  ///////end of parse2

//ssend
/*
void print_res(int rec_param)
{SERIAL.print(F( "< ") );   SERIAL.print(recievedFlag);SERIAL.print(F( " = ") );  SERIAL.print(rec_param);  SERIAL.print(F( " >") );}
void print_res(byte rec_param)
{SERIAL.print(F( "< ") );   SERIAL.print(recievedFlag);SERIAL.print(F( " = ") );  SERIAL.print(rec_param);  SERIAL.print(F( " >") );}
*/



void send_serial_data() {     //ssend
  parse2();
  // parsing();
  if (recievedFlag) {SERIAL.print(F( "FLAG = ") );SERIAL.println(recievedFlag);print_values(); recievedFlag = 0;}

  ///////////////////////////////////////////////////////

  //SERIAL.print(F( "?") );SERIAL.print( t_evap,0 );SERIAL.print(F( "=") );SERIAL.print( t_suct,0 );SERIAL.print(F( "=") );SERIAL.println( t_ul,0 );
  //SERIAL.print(F( "=") );SERIAL.print( t_ret,0 );
  //SERIAL.print(F( "&") );SERIAL.print(F( "%") );
  SERIAL.print(F( "?") );
  SERIAL.print(F( "id  ") ); SERIAL.println( HP_id );
  SERIAL.print(F( "uptime=") ); SERIAL.print( uptime / 60 ); // in hours
  SERIAL.print(F( " pwr_on=") ); SERIAL.print( startup_counter);
  SERIAL.print(F( " hour=") ); SERIAL.print( hours );
  SERIAL.print(F( "  min=") ); SERIAL.println( minutes );
  //SERIAL.print(F( " ON_day=") );SERIAL.print( comp_on_day_time/60 );SERIAL.print(F( " ON_night=") );SERIAL.println( comp_on_night_time/60 );
  SERIAL.print(F( "kWTH_day=:") ); SERIAL.print( POWER * comp_on_day_time / 3600000.0, 1 ); SERIAL.print(F( " kWTH_night=:") ); SERIAL.println( POWER* comp_on_night_time / 3600000.0, 1 );

  SERIAL.print(F( "df_neg_count=") ); SERIAL.print( defrost_neg_count); SERIAL.print(F( " df_pos_count=") ); SERIAL.println( defrost_pos_count);

  SERIAL.print(F( "t_room=:") ); SERIAL.print( t_room, 1 ); SERIAL.print (F( " t_room_max=") ); SERIAL.print( t_room_max); SERIAL.print(F( " t_ul=") ); SERIAL.println( t_ul, 1 );
  SERIAL.print(F( "t_evap=:") ); SERIAL.print( t_evap, 1 ); SERIAL.print(F( " t_suct=:") ); SERIAL.print( t_suct, 1 ); SERIAL.print(F( " t_ret=") ); SERIAL.print( t_ret, 1 ); SERIAL.print(F( " t_hi=") ); SERIAL.println( t_hi, 1 );

  SERIAL.print(F( "delta_DF(F)=") ); SERIAL.print( defrost_delta ); SERIAL.print(F( " stop_DN(f)=") ); SERIAL.print( t_stop_dn);
  SERIAL.print(F( " steps=") ); SERIAL.print( eev_current_position ); SERIAL.print(F( "  nulst=") ); SERIAL.println( nulst );


  SERIAL.print(F( "Kp=") ); SERIAL.print( kp );
  SERIAL.print(F( "  Kd=") ); SERIAL.print( kd );
  SERIAL.print(F( " COMP=") ); SERIAL.print( compressor_flag);

  SERIAL.print(F( " cycle_minutes=") ); SERIAL.println( cycle_minutes); SERIAL.print(F( " count=") ); SERIAL.print( i );
  SERIAL.print(F( " T_err=") ); SERIAL.print( error_temp_count); SERIAL.print(F( " HU=") ); SERIAL.print(err__counter);
  SERIAL.print(F( " ON  H,M=") ); SERIAL.print(hours_comp_off); SERIAL.print(F( "=") ); SERIAL.println(minutes_comp_off);
  //SERIAL.print(F( "OFF H,M=") ); SERIAL.print(hours_comp_off); SERIAL.print(F( "=") ); SERIAL.println(minutes_comp_off);
  SERIAL.print(F( " =") ); SERIAL.print(flag_c_pump);
  SERIAL.print(F( " =") ); SERIAL.print(flag_vent);
  SERIAL.print(F( " =") ); SERIAL.print(flag_4way);
  SERIAL.print(F( " =") ); SERIAL.println(status_hp);

  SERIAL.print(F( "&") ); SERIAL.println(F( "%") );
}
//print_temp_errors();  }


/////////////////////////////////////////////////////////////////////////////// rrelays

 
void relays() {
   SERIAL.print(F( "RELAYS") );
  protection();
  ////every 3 hours compressor on  reset eev position
  if (millis() - eev_reset_counter > 20800000)  {
    eev_reset_counter = 0;  //// BREZIK
   // eev_runToNewPosition(STEPS + 1);
    //eev_init1(480,0);
     eev_init1(0,480);
  }
eev_init1(0,480);
  eev_runToNewPosition(nulst);



 if  (fwinv==0){ valve_on();    }

  comp_on();  vent_on();   c_pump_on();
  protect_flag = 0;
}

//#ifdef CALIBRATION 

void calibr(int calib )
{ byte n_pin=(int)calib/1000;
  float calibration_temp = (float)(calib-n_pin*1000) / 10.; 

coeff_calib[n_pin] = calibr1(calibration_temp, n_pin );
if (n_pin==9){
  coeff_calib[0] = calibr1(calibration_temp, 0 ); coeff_calib[1] = calibr1(calibration_temp, 1 ); coeff_calib[2] = calibr1(calibration_temp, 2 );
   coeff_calib[3] = calibr1(calibration_temp, 3 );  coeff_calib[6] = calibr1(calibration_temp, 6); coeff_calib[7] = calibr1(calibration_temp, 7 );
}
  byte i = 0; while (i < 8) {
    SERIAL.println(coeff_calib[i]);
    i++;
  }
  EEPROM.put(54, coeff_calib[0]); EEPROM.put(56, coeff_calib[1]); EEPROM.put(58, coeff_calib[2]);
  EEPROM.put(60, coeff_calib[3]); EEPROM.put(62, coeff_calib[6]); EEPROM.put(64, coeff_calib[7]);

  
}
int calibr1(float calibration_temp, byte pin_temp) {
  SERIAL.println(F("CAL")); int  coeff_t_calib = 1000, i = 0; float t_calib;
  while (i < 100) {
    i++; t_calib = a_temp(pin_temp, coeff_t_calib); my_Delay(100); //SERIAL.print(t_calib, 10 );SERIAL.print(F(" --t_calib--coeff--"));SERIAL.println( coeff_t_calib);
    if (t_calib <= (calibration_temp + 0.1) && t_calib >= (calibration_temp - 0.1))
    {
      SERIAL.println(t_calib, 2 );  //SERIAL.print(F("SUCC "));SERIAL.print(F("--"));SERIAL.println( coeff_t_calib);
      return coeff_t_calib;
    }
    if (t_calib < calibration_temp - 0.1) {
      if (coeff_t_calib < 805) {
        SERIAL.println(F("NO -SUCCESS"));
        return 1000;
      }{
        coeff_t_calib--;
      }
    }
    if (t_calib > calibration_temp + 0.1) {
      if (coeff_t_calib > 1195) {
        SERIAL.println(F("NO +SUCCESS"));
        return 1000;
      }{
        coeff_t_calib++;
      }
    }
  }
}
//#endif












/*  EEV from dig pins

  //step_array={B00000001,B00000011,00000010,B00000110,B00000100,B00001100,B00001000,B00001001};

  void b0001(){PORTC=B00000001;}//my_Delay(dl);}
  void b0010(){PORTC=B00000010;}//my_Delay(dl);}
  void b0100(){PORTC=B00000100;}//my_Delay(dl);}
  void b1000(){PORTC=B00001000;}//my_Delay(dl);}
  void b1100(){PORTC=B00001100;}//my_Delay(dl);}
  void b0110(){PORTC=B00000110;}//my_Delay(dl);}
  void b0011(){PORTC=B00000011;}//my_Delay(dl);}
  void b1001(){PORTC=B00001001;}//my_Delay(dl);}
  void b0000(){PORTC=B00000000;}//my_Delay(dl);}





  void steps_do( int start_step,  int stop_step)
  {
     int delta = start_step < stop_step ? 1 : -1;

    for (int i = start_step+delta;; i+=delta) {
        switch (i & 7) {
            case 0: b1001(); break;
            case 1: b1000(); break;
            case 2: b1100(); break;
            case 3: b0100(); break;
            case 4: b0110(); break;
            case 5: b0010(); break;
            case 6: b0011(); break;
            case 7: b0001(); break;
        }
        my_Delay(dl);
        if (i == stop_step)
            break;
    }
    b0000();
    my_Delay(dl);
  }
*/






















/*
  ÐÐ°ÑÑÐ¸Ð½Ð³ ÑÐ°Ð·Ð½ÑÑ Ð¿Ð°ÐºÐµÑÐ¾Ð² Ð¿Ð¾ ÐºÐ»ÑÑÐµÐ²ÑÐ¼ "Ð¿ÑÐµÑÐ¸ÐºÑÐ°Ð¼", ÑÑÑÑ Ð±Ð¾Ð»ÐµÐµ Ð¾Ð¿ÑÐ¸Ð¼Ð°Ð»ÑÐ½ÑÐ¹ Ð²Ð°ÑÐ¸Ð°Ð½Ñ Ð±ÐµÐ· Ð¸ÑÐ¿Ð¾Ð»ÑÐ·Ð¾Ð²Ð°Ð½Ð¸Ñ ÑÑÑÐ¾Ðº
  Ð ÐµÐ¶Ð¸Ð¼ ÑÐ°Ð±Ð¾ÑÑ Ð¿Ð¾Ð»Ð½Ð¾ÑÑÑÑ "Ð¿ÑÐ¾Ð·ÑÐ°ÑÐ½ÑÐ¹" (not blocking), ÑÐ°ÐºÐ¶Ðµ ÑÐ´ÐµÐ»Ð°Ð½ ÑÐ°Ð¹Ð¼Ð°ÑÑ
  ÐÑÐµÑÐ¸ÐºÑ ÑÐ¾ÑÑÐ¾Ð¸Ñ Ð¸Ð· Ð¾Ð´Ð½Ð¾Ð³Ð¾ Ð±ÑÐºÐ²ÐµÐ½Ð½Ð¾Ð³Ð¾ ÑÐ¸Ð¼Ð²Ð¾Ð»Ð° (Ð² ÑÑÐ¾Ð¼ Ð¿ÑÐ¸Ð¼ÐµÑÐµ a, b, c...)
  Ð¢Ð°ÐºÐ¸Ð¼ Ð¾Ð±ÑÐ°Ð·Ð¾Ð¼ Ð¿Ð°ÐºÐµÑ Ð¸Ð¼ÐµÐµÑ Ð²Ð¸Ð´: a950 - Ð¿ÐµÑÐµÐ¼ÐµÐ½Ð½Ð¾Ð¹ motor1 Ð±ÑÐ´ÐµÑ Ð¿ÑÐ¸ÑÐ²Ð¾ÐµÐ½Ð¾ 950
  d1 - Ð¿ÐµÑÐµÐ¼ÐµÐ½Ð½Ð¾Ð¹ button2 Ð±ÑÐ´ÐµÑ Ð¿ÑÐ¸ÑÐ²Ð¾ÐµÐ½Ð¾ ÑÐ¸ÑÐ»Ð¾ 1
*/
/*
   void parsing() {
  hours_set=77; minutes_set=77; temp_set=77; set_st=500;  set_kp=511; set_kd=511;set_ki=511;
  set_nulst=500;set_t_stop_dn = 100,eprom_addr=1024;set_defrost_delta=20;
  for (byte pars_i = 0; pars_i <= 20; pars_i++) {
  if (SERIAL.available() > 0) {                 // ÐµÑÐ»Ð¸ ÐµÑÑÑ ÑÑÐ¾ ÑÐ¾ Ð½Ð° Ð²ÑÐ¾Ð´
    char thisChar = SERIAL.read();              // Ð¿ÑÐ¸Ð½Ð¸Ð¼Ð°ÐµÐ¼ Ð±Ð°Ð¹Ñ
    if (startParse) {                           // ÐµÑÐ»Ð¸ Ð¿Ð°ÑÑÐ¸Ð¼
      if (! isDigit(thisChar)) {                // ÐµÑÐ»Ð¸ Ð¿ÑÐ¸ÑÐ¾Ð´Ð¸Ñ ÐÐ Ð¦ÐÐ¤Ð Ð
        switch (header) {                       // ÑÐ°ÑÐºÐ¸Ð´ÑÐ²Ð°ÐµÐ¼ Ð¿Ð¾ Ð¿ÐµÑÐµÐ¼ÐµÐ½Ð½ÑÐ¼
          case 'h':           // ÐµÑÐ»Ð¸ Ð·Ð°Ð³Ð¾Ð»Ð¾Ð²Ð¾Ðº Ð°
             hours_set = intValue;

            break;
          case 'm':                             // ÐµÑÐ»Ð¸ Ð·Ð°Ð³Ð¾Ð»Ð¾Ð²Ð¾Ðº b, Ð¸ ÑÐ°Ðº Ð´Ð°Ð»ÐµÐµ
            minutes_set= intValue;

            break;
          case 't':
            temp_set= intValue;
            break;
            case 'n':
            set_nulst= intValue;
            break;
            case 'p':
            set_kp= intValue;
            break;
            case 'd':
            set_kd= intValue;
            break;
            case 'i':
            set_ki= intValue;
            break;
          case 's':
            set_st = intValue;
            break;
          case 'f':
           set_t_stop_dn = intValue;
            break;
          case 'F':
            set_defrost_delta=intValue;
            break;
            case 'S':
            eeprom_save();
            break;
            case 'u':
            force_on_hours=1;  begin_plus_force_on_minutes=120+millis()/60000;
            t_room_max_tmp=t_room_max_day;  t_room_max_day=22;
             SERIAL.println(F( "120min cycle") );
            break;
            case 'N':
             dirty_workaround();
            break;
            case 'q':
            eprom_addr=intValue;
             break;
            case 'w':
            eprom_data=intValue;
             break;

             case 'z':
           complete_stop(88);
             break;
             case 'r':
         eeprom_read();
             break;

        }
        recievedFlag = 1;                  // Ð´Ð°Ð½Ð½ÑÐµ Ð¿ÑÐ¸Ð½ÑÑÑ
        startParse = false;                   // Ð¿Ð°ÑÑÐ¸Ð½Ð³ Ð·Ð°Ð²ÐµÑÑÑÐ½
      } else {                                // ÐµÑÐ»Ð¸ Ð¿ÑÐ¸Ð½ÑÑÑÐ¹ Ð±Ð°Ð¹Ñ Ð²ÑÑ ÑÐ°ÐºÐ¸ ÑÐ¸ÑÑÐ°
        intValue = intValue * 10 + (thisChar - '0');  // Ñ ÐºÐ°Ð¶Ð´ÑÐ¼ Ð¿ÑÐ¸Ð½ÑÑÑÐ¼ ÑÐ¸ÑÐ»Ð¾ ÑÐ°ÑÑÑÑ ÑÐ»ÐµÐ²Ð° Ð½Ð°Ð¿ÑÐ°Ð²Ð¾
      }
    }
    if (isAlpha(thisChar) && !startParse) {     // ÐµÑÐ»Ð¸ Ð¿ÑÐµÑÐ¸ÐºÑ ÐÐ£ÐÐÐ Ð¸ Ð¿Ð°ÑÑÐ¸Ð½Ð³ Ð½Ðµ Ð¸Ð´ÑÑ
      header = thisChar;                        // Ð·Ð°Ð¿Ð¾Ð¼Ð¸Ð½Ð°ÐµÐ¼ Ð¿ÑÐµÑÐ¸ÐºÑ
      intValue = 0;                             // Ð¾Ð±Ð½ÑÐ»ÑÐµÐ¼
      startParse = true;                        // ÑÐ»Ð°Ð³ Ð½Ð° Ð¿Ð°ÑÑÐ¸Ð½Ð³
      parseTime = millis();                     // Ð·Ð°Ð¿Ð¾Ð¼Ð¸Ð½Ð°ÐµÐ¼ ÑÐ°Ð¹Ð¼ÐµÑ
    }
  }
  if (startParse && (millis() - parseTime > TIMEOUT)) {
    startParse = false;                   // Ð¿Ð°ÑÑÐ¸Ð½Ð³ Ð·Ð°Ð²ÐµÑÑÑÐ½ Ð¿Ð¾ Ð¿ÑÐ¸ÑÐ¸Ð½Ðµ ÑÐ°Ð¹Ð¼Ð°ÑÑÐ°
  }
  }
  }

*/


/*
  void preheat_routine() {// SERIAL.println(F("P_H"));
  status_hp=6;
  byte pppp = 0;
  #ifdef VALVE_4WAY
  valve_on(); //vvv
  #endif
  vent_on(); comp_on();   if (t_ret <= pre_heat) { eev();
    while (pppp < 5) {
      byte ppp = 0; pppp++;  read_print(); if (t_ret > (pre_heat)) {
        c_pump_on();
        return;
      } preheat_count = (pre_heat - t_ret) * preheat_pause_const;
      c_pump_off(); SERIAL.println(F("P_HEAT1 ")); my_Delay(5000);
      while (ppp <= preheat_count) {
        ppp++;

        my_Delay(1000);
        if (ppp > 10) {
          c_pump_on();
          break;
        }
      }
      c_pump_on();  SERIAL.println(F("PUMP_ON")); my_Delay(2000);
    }
  }
  }

*/


/*      begin 18b20


  //TEST

  #include "DallasTemperature.h"
  OneWire oneWire; DallasTemperature sensors(&oneWire);   // we use ds2482  ÑÐºÐ¾Ð¿Ð¸ÑÐ¾Ð²Ð°ÑÑ ÑÐ°Ð¹Ð»Ñ Ð¸Ð·  ds2482_bus master/1
  DeviceAddress at_suct ={0x28, 0x6C, 0x33, 0x77, 0x91, 0x13, 0x02, 0xC2};
  DeviceAddress at_evap ={0x28, 0x78, 0x70, 0x75, 0xD0, 0x01, 0x3C, 0xA3};
  DeviceAddress at_room = {0x28, 0xFF, 0x81, 0x87, 0xC4, 0x17, 0x04, 0x3F};
  DeviceAddress at_hi = {0x28, 0x27, 0x64, 0x77, 0x91, 0x10, 0x02, 0xDE}; // T_HI test /////////////////////////////////////g
  DeviceAddress at_ul = {0x28, 0xFF, 0x23, 0xEA, 0x31, 0x17, 0x03, 0xB9}; //UL
  DeviceAddress at_ret = {0x28, 0xFF, 0xFA, 0x84, 0xC4, 0x17, 0x04, 0xAA}; // RET


  void d_temp_reading(){byte qqq = 0, qq = 0; boolean error_temp;
  do {
    sensors.requestTemperatures(); my_Delay(800);
    qq++;
    qqq++;

    if (qqq > 30) {
      complete_stop(444);
    }
    if (qq > 10) {

      
      digitalWrite(power_relay_18b20, 0);my_Delay(5000);digitalWrite(power_relay_18b20, 1);
      qq = 0;
    }
    //t_room =15; t_ul=15; t_isp =15;t_hi=15; t_ret=15;t_suct =15;t_evap =15;  //test temp

    t_room = sensors.getTempC(at_room); my_Delay(100);
    t_ul = sensors.getTempC(at_ul); my_Delay(100);
    t_hi = sensors.getTempC(at_hi); my_Delay(100);
    t_ret = sensors.getTempC(at_ret); my_Delay(100);
    t_suct = sensors.getTempC(at_suct); my_Delay(100);
    t_evap = sensors.getTempC(at_evap); my_Delay(100);

    my_Delay(100);

    error_temp = 0;
    if (abs(t_ret)>90 ){error_temp=1;error_temp_count++;t_ret_err++;}
    if (abs(t_room)>90){error_temp=1;error_temp_count++;t_room_err++;}
    if (abs(t_ul)>90){error_temp=1;error_temp_count++;t_ul_err++;}
    if (abs(t_evap)>90){error_temp=1;error_temp_count++;t_evap_err++;}
    if (abs(t_suct)>90){error_temp=1;error_temp_count++;t_suct_err++;}
    if (abs(t_hi)>90){error_temp=1;error_temp_count++;t_hi_err++;}
    if (error_temp==1){SERIAL.println(F(" error_temp")); print_temp_errors();}

  //  if (abs(t_ret) > 79 || abs(t_room) > 79 || abs(t_ul) > 79 ||  abs(t_hi) > 95 || abs(t_suct) > 100 || abs(t_evap) > 79) {error_temp=1;
    // SERIAL.print(t_room);SERIAL.println(F("t_room "));SERIAL.print(t_ul);SERIAL.println(F("t_ul "));SERIAL.print(t_suct);SERIAL.println(F("t_suct "));
    // SERIAL.print(t_evap);SERIAL.println(F("t_evap "));SERIAL.print(t_hi);SERIAL.println(F("t_hi "));SERIAL.print(t_ret);SERIAL.println(F("t_ret "));
     //error_temp_count++;SERIAL.println(F(" error_temp1"));    } else {      error_temp = 0;    }
      ///eev
    //my_Delay(500);


  } while (error_temp == 1);
  }



 





*/
//end 18b20


 void print_temp_errors(){  SERIAL.println( F(".") );
  SERIAL.print(F( " t_room_er ") ); SERIAL.print( t_room_err);
  SERIAL.print(F( " t_ul_er ") ); SERIAL.print( t_ul_err);
  SERIAL.print(F( " t_evap_er ") ); SERIAL.println( t_evap_err);
  SERIAL.print(F( " t_suct_er ") ); SERIAL.print( t_suct_err);
  SERIAL.print(F( " t_ret_er ") ); SERIAL.print( t_ret_err);
  SERIAL.print(F( " t_hi_er ") ); SERIAL.println( t_hi_err);
  SERIAL.println( F(".") );
  }



/*
  print_clear();
  print_u8x8(0, 1, "hour"); print_u8x8(0, 2, "min"); print_u8x8(0, 3, "c_night"); print_u8x8(0, 4, "ERR");
  print_u8x8(0, 5, "step"); print_u8x8(0, 6, "count_"); print_u8x8(0, 7, "t_max");

  print_u8x8(7, 1, hours); print_u8x8(7, 2, minutes); print_u8x8(9, 3, comp_on_night_time);
  print_u8x8(9, 5, eev_current_position);
  print_u8x8(9, 4, error_temp_count);
  print_u8x8(9, 7, t_room_max);

  my_Delay(4000);

  print_clear();


  // print_u8x8(4,0, "=cy");

  print_u8x8(5, 1, "t_ev");  print_u8x8(5, 2, "t_su");print_u8x8(5, 3, "t_ul"); print_u8x8(5, 4, "t_hi");
  print_u8x8(5, 5, "t_ret"); print_u8x8(5, 6, "t_room"); //print_u8x8(0,7,"t=");

  print_u8x8(0, 0, i); print_u8x8(4, 0, alarm_delay);
  print_u8x8(0, 1, t_evap); print_u8x8(0, 2, t_suct); print_u8x8(0, 3, t_ul); print_u8x8(0, 4, t_hi); print_u8x8(11, 4, t_ret_max);
  print_u8x8(0, 5, t_ret); print_u8x8(0, 6, t_room); print_u8x8(10, 1, delta_t1);

  // print_u8x8(0, 7, uptime);
  print_u8x8(6, 7, comp_on_day_time ); print_u8x8(11, 2, defrost_neg_count); print_u8x8(11, 3, defrost_pos_count);

  //my_Delay(4000);print_clear();int ggg=compressor_last_on_millis/1000; print_u8x8(1,7,ggg);

  //eeprom_every_hour_save();

*/

//     begin 18b20


#ifdef DIGITAL_SENSORS
  void d_temp_reading()
  {byte qqq = 0, qq = 0; boolean error_temp;
  do {
    sensors.requestTemperatures(); my_Delay(800);
    qq++;
    qqq++;
  
    if (qqq > 30) {
      complete_stop(444);
    }
   // if (qq > 10) {

      // ÑÑÑ ÑÑÐ°Ð²Ð¸Ð¼ ÑÐ±ÑÐ¾Ñ Ð»Ð¸Ð½Ð¸Ð¸ Ð¿Ð¸ÑÐ°Ð½Ð¸Ñ 18Ð±20
      //digitalWrite(power_relay_18b20, 0);my_Delay(5000);digitalWrite(power_relay_18b20, 1);
     // qq = 0;
   // }
    //t_room =15; t_ul=15; t_isp =15;t_hi=15; t_ret=15;t_suct =15;t_evap =15;  //test temp

    t_room = sensors.getTempC(at_room); my_Delay(100);
    t_ul = sensors.getTempC(at_ul); my_Delay(100);
    t_hi = sensors.getTempC(at_hi); my_Delay(100);
    t_ret = sensors.getTempC(at_ret); my_Delay(100);
    t_suct = sensors.getTempC(at_suct); my_Delay(100);
    t_evap = sensors.getTempC(at_evap); my_Delay(100);

    my_Delay(100);

    error_temp = 0;
    if (abs(t_ret)>90 ){error_temp=1;error_temp_count++;t_ret_err++;}
    if (abs(t_room)>90){error_temp=1;error_temp_count++;t_room_err++;}
    if (abs(t_ul)>90){error_temp=1;error_temp_count++;t_ul_err++;}
    if (abs(t_evap)>90){error_temp=1;error_temp_count++;t_evap_err++;}
    if (abs(t_suct)>90){error_temp=1;error_temp_count++;t_suct_err++;}
    if (abs(t_hi)>90){error_temp=1;error_temp_count++;t_hi_err++;}
    if (error_temp==1){SERIAL.println(F(" error_temp")); print_temp_errors();}

  //  if (abs(t_ret) > 79 || abs(t_room) > 79 || abs(t_ul) > 79 ||  abs(t_hi) > 95 || abs(t_suct) > 100 || abs(t_evap) > 79) {error_temp=1;
    // SERIAL.print(t_room);SERIAL.println(F("t_room "));SERIAL.print(t_ul);SERIAL.println(F("t_ul "));SERIAL.print(t_suct);SERIAL.println(F("t_suct "));
    // SERIAL.print(t_evap);SERIAL.println(F("t_evap "));SERIAL.print(t_hi);SERIAL.println(F("t_hi "));SERIAL.print(t_ret);SERIAL.println(F("t_ret "));
     //error_temp_count++;SERIAL.println(F(" error_temp1"));    } else {      error_temp = 0;    }
      ///eev
    //my_Delay(500);


  } while (error_temp == 1);
  }
#endif
//end 18b20

/*
void dirty_workaround() {
  if (dn_flag == 1) {
    SERIAL.println(F( "D_NEG!!!") );
    return;
  }
  dirty_workaround_ser(); comp_off(); valve_off(); vent_off(); my_Delay(10000); c_pump_on(); comp_on();
  eev_runToNewPosition(eev_current_position + 10); my_Delay(1000); dirty_workaround_ser();
  eev_runToNewPosition(eev_current_position + 10); my_Delay(1000); dirty_workaround_ser();
  eev_runToNewPosition(eev_current_position + 10); my_Delay(10000); dirty_workaround_ser();
  eev_runToNewPosition(eev_current_position + 10); my_Delay(1000);
  eev_runToNewPosition(eev_current_position + 10); my_Delay(10000); dirty_workaround_ser();
  comp_off(); valve_on(); 
  steps_do(0,480);  eev_current_position = 480;  
   my_Delay(10000); valve_off();
  my_Delay(10000); valve_on(); my_Delay(10000); eev_runToNewPosition(nulst);
  vent_on(); comp_on();
}
void dirty_workaround_ser() {
  SERIAL.println(F( "dirty_W") );
}


if (turn_on == 1) {
      protection();
      turn_on = 0;
      i = 0;
      main_millis = millis();
      relays();
    }
    



/////////////////////////////////////////////////////////////////////////////////////////////////////// def neg

void defrost_negative_air() {
  dn_flag = 1; status_hp = 3;
  c_pump_off(); comp_off(); i = 0; defrost_neg_count++;

  read_print();


  while (t_evap < t_ul - 3 || i < 12) {
    i++; SERIAL.println(F( "BL_NG") );
    my_Delay(2000);  /// wait to warm up isp by blower
    read_print();
  } i = 0;

#ifdef VALVE_4WAY
  valve_off(); ///vvv
#endif
#ifdef VALVE_4WAY_INV
  valve_on(); ///vvv
#endif
  //negative_defrost_steps=nulst;
  vent_off(); my_Delay(5000); eev_runToNewPosition(negative_defrost_steps); comp_on(); // start defrost


  while (t_evap < t_stop_dn) {
    SERIAL.println(F( "DN") );
    i++;
    if (i > 40) {
      break;
    } protection();

    my_Delay(2000);
  }

  comp_off();  my_Delay(10000);

#ifdef VALVE_4WAY
  valve_on(); my_Delay(1000); valve_off(); my_Delay(1000); valve_on(); ///vvv
#endif
#ifdef VALVE_4WAY_INV
  valve_off(); ///vvv
#endif
  my_Delay(5000); eev_runToNewPosition(nulst - negative_after_defrost_steps);
  comp_on(); my_Delay(20000); c_pump_on(); my_Delay(10000); //// start heating

  ////////// ///////////// to take excess heat from evaporator may be by temp better?


  vent_on(); i = 0;  defrost_millis = millis(); my_Delay(10000); //reset counter ////// thats all, return
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

void c_test(){
////contactor test 
byte rr=0;
while(1){rr++;digitalWrite(comp, on_pin);SERIAL.print("COMP_ON   ");
SERIAL.println(digitalRead(pressostat_pin));a_temp_reading();
my_Delay(10000);digitalWrite(comp, off_pin);my_Delay(1000);SERIAL.print("COMP_OFF  ");SERIAL.println(rr);}
}



void full_eev_init(){SERIAL.println(F("FINIT"));comp_off();
  valve_off();    vent_off();   c_pump_off(); my_Delay(30000);
  eev_init1(480,0); relays();

}

void eev_init(){SERIAL.println(F("EEVINIT")); eev_reset_counter=millis();
  SERIAL.print(F("EEV 480-> 0 ")); steps_do(480,0); steps_do(0,nulst); eev_current_position = nulst;
  SERIAL.println( F("EEV RESET") );
//SERIAL.print(F("EEV 0-> 480 ")); steps_do(0,480);  eev_current_position = 480;
//SERIAL.println( F("EEV RESET") );
}




*/
//////oooold parce
/*
   // if (0 <= hours_set && hours_set <= 23) {
     // setTime(hours_set, 0, 0, 7, 1, 2023);
      //RTC.set(now());    }

    if (minutes_set >= 0 && minutes_set <= 59) {
      byte hours_set1 = hour();
      setTime(hours_set1, minutes_set, 0, 10, 1, 2019);
      RTC.set(now());    }

    if (7 <= temp_set && temp_set <= ROOM_TMAX) {
      t_room_max_day = temp_set;
      EEPROM.put(16, t_room_max_day);  
    }

    //if (15 <= set_t_ret && set_t_ret <50) {
     //t_ret_max_day=set_t_ret;
      //EEPROM.put(70, t_ret_max_day);
    //}
    if (set_st >= -1000 && set_st <= 1000) {
      eev_manual_flag = 1;
      st = set_st;
      eev_runToNewPosition(st);
    }

    if (set_nulst >= 0 && set_nulst <= STEPS) {
      nulst = set_nulst;
      EEPROM.put(0, nulst);
      eev_manual_flag = 0;
    }
    
    if (set_kp >= 0 && set_kp <= 500) {
      kp = set_kp;
      EEPROM.put(2, kp);
      eev_manual_flag = 0;
    }
    if (set_kd >= 0 && set_kd <= 500) {
      kd = set_kd;
      EEPROM.put(4, kd);
      eev_manual_flag = 0;
    }
   
   
   
   
   // if (set_negative_defrost_steps > 10 && set_negative_defrost_steps < 480)
    //{
      //negative_defrost_steps = set_negative_defrost_steps;
      //EEPROM.put(66, negative_defrost_steps);
    //}//SERIAL.println(negative_defrost_steps); }

    //if(eprom_addr>=0&&eprom_addr<1024){
    //EEPROM.put(eprom_addr,eprom_data);
    //EEPROM.get(eprom_addr,eprom_data);SERIAL.println();
    //SERIAL.print(eprom_data);SERIAL.print(F( " from addr-") );
    //SERIAL.print(eprom_addr); SERIAL.println(); }

    // Ð²ÑÐ²Ð¾Ð´Ð¸Ð¼ Ð² Ð¿Ð¾ÑÑ Ð´Ð»Ñ Ð¾ÑÐ»Ð°Ð´ÐºÐ¸
    // SERIAL.print(hours_set); SERIAL.print(" ");
    // SERIAL.print(minutes_set); SERIAL.print(" ");
    // SERIAL.print(temp_set); SERIAL.print(" "); SERIAL.print(set_nulst); SERIAL.print(" ");
    //SERIAL.print(set_kp); SERIAL.print(" ");SERIAL.print(set_kd); SERIAL.print(" ");
    //SERIAL.print(set_st); SERIAL.print(" "); SERIAL.print(set_t_stop_dn); SERIAL.println();
    recievedFlag = 0;
  */



 //SERIAL.println(F("EEV move ")); SERIAL.print(i);
    //SERIAL.println(PORTB, BIN); //delay(dl);
     //byte  PORTB_before_mask = PORTB & B11110000;
    /*
    switch (i & 7) {
      case 0: PORTB = PORTB_before_mask | 9; break;  //1001
      case 1: PORTB = PORTB_before_mask | 8; break;  //1000
      case 2: PORTB = PORTB_before_mask | 12; break; //1100
      case 3: PORTB = PORTB_before_mask | 4; break;  //0100
      case 4: PORTB = PORTB_before_mask | 6; break;  //0110
      case 5: PORTB = PORTB_before_mask | 2; break;  //0010
      case 6: PORTB = PORTB_before_mask | 3; break;  //0011
      case 7: PORTB = PORTB_before_mask | 1; break;  //0001
    }
    */
    //#define  FOURWAY_INVERTED 0
//#define NORM_4WAY_DEFROST 1  //#define NONSTOP_4WAY_DEFROST
//#define AIR_AIR 0
//#define INSULSLAB 0
//#define PRESSOSTAT_PIN_Olya // implemented as cfg_
//#define PRESSOSTAT_PIN_NORM
//#if (FOURWAY_INVERTED == 1)   
//#define  VALVE_4WAY_INV 
//#pragma message "4W INV"
//#else             
//#define VALVE_4WAY  
//#pragma message "4W NORM"
//#endif
//#define init_key  26//68  ////kkey
//#ifdef VALVE_4WAY
//#define defrost_negative() defrost_negative_water_4way()
//#pragma message "4W  NORM"
//#endif

//#ifdef VALVE_4WAY_INV
//#define defrost_negative() defrost_negative_water_4way()
//#pragma message "4W I"
//#endif


 // #if (INSULSLAB == 1)
  //byte k_k=4;
  //if (t_ul>=t_kk+2){k_k= t_ul-t_kk;} else{k_k=2;}
  //if (status_hp  == 4||status_hp  == 5){alarm_delay1=alarm_delay*k_k;}
  //#else 
  //if (status_hp  != 4){alarm_delay1=alarm_delay*3;}
  //#endif
 /* 
byte k_k=4;
if(insslab==1){
  if (t_ul>=t_kk+2){k_k= t_ul-t_kk;} else{k_k=2;}
  if (status_hp  == 4||status_hp  == 5){alarm_delay1=alarm_delay*k_k;}}
else{if (status_hp  != 4){alarm_delay1=alarm_delay*3;}}
*/

//#define CALIBRATION   ///if calibration needed 
//#define PRESSOSTAT_FLAG  ///  writing pr flag in eprom
//#define STRAZA
//#define IVAN
#ifdef TEST
#ifdef DIGITAL_SENSORS
#include "DallasTemperature.h"
  OneWire oneWire; DallasTemperature sensors(&oneWire);   // we use ds2482  ÑÐºÐ¾Ð¿Ð¸ÑÐ¾Ð²Ð°ÑÑ ÑÐ°Ð¹Ð»Ñ Ð¸Ð·  ds2482_bus master/1
  DeviceAddress at_suct ={0x28, 0x6C, 0x33, 0x77, 0x91, 0x13, 0x02, 0xC2};
  DeviceAddress at_evap ={0x28, 0x78, 0x70, 0x75, 0xD0, 0x01, 0x3C, 0xA3};
  DeviceAddress at_room = {0x28, 0xFF, 0x81, 0x87, 0xC4, 0x17, 0x04, 0x3F};
  DeviceAddress at_hi = {0x28, 0x27, 0x64, 0x77, 0x91, 0x10, 0x02, 0xDE}; // T_HI test /////////////////////////////////////g
  DeviceAddress at_ul = {0x28, 0xFF, 0x23, 0xEA, 0x31, 0x17, 0x03, 0xB9}; //UL
  DeviceAddress at_ret = {0x28, 0xFF, 0xFA, 0x84, 0xC4, 0x17, 0x04, 0xAA}; // RET
#endif
#endif

