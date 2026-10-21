/**
 *
 * transform to human-readable messages
 *
**/




int get_reset_reason(int icore) { 
   return (int) rtc_get_reset_reason( (RESET_REASON) icore);  
}

void print_reset_reason(int icore) {
  int reason = get_reset_reason(icore);
  switch ( reason)
  {
    case 1 : Serial.println ("POWERON_RESET");break;          /**<1, Vbat power on reset*/
    case 3 : Serial.println ("SW_RESET");break;               /**<3, Software reset digital core*/
    case 4 : Serial.println ("OWDT_RESET");break;             /**<4, Legacy watch dog reset digital core*/
    case 5 : Serial.println ("DEEPSLEEP_RESET");break;        /**<5, Deep Sleep reset digital core*/
    case 6 : Serial.println ("SDIO_RESET");break;             /**<6, Reset by SLC module, reset digital core*/
    case 7 : Serial.println ("TG0WDT_SYS_RESET");break;       /**<7, Timer Group0 Watch dog reset digital core*/
    case 8 : Serial.println ("TG1WDT_SYS_RESET");break;       /**<8, Timer Group1 Watch dog reset digital core*/
    case 9 : Serial.println ("RTCWDT_SYS_RESET");break;       /**<9, RTC Watch dog Reset digital core*/
    case 10 : Serial.println ("INTRUSION_RESET");break;       /**<10, Instrusion tested to reset CPU*/
    case 11 : Serial.println ("TGWDT_CPU_RESET");break;       /**<11, Time Group reset CPU*/
    case 12 : Serial.println ("SW_CPU_RESET");break;          /**<12, Software reset CPU*/
    case 13 : Serial.println ("RTCWDT_CPU_RESET");break;      /**<13, RTC Watch dog Reset CPU*/
    case 14 : Serial.println ("EXT_CPU_RESET");break;         /**<14, for APP CPU, reseted by PRO CPU*/
    case 15 : Serial.println ("RTCWDT_BROWN_OUT_RESET");break;/**<15, Reset when the vdd voltage is not stable*/
    case 16 : Serial.println ("RTCWDT_RTC_RESET");break;      /**<16, RTC Watch dog reset digital core and rtc module*/
    default : Serial.println ("NO_MEAN");
  }
}


String reset_reason_message = "";
String verbose_print_reset_reason(int reason) {
  switch ( reason) {
    case 1  : reset_reason_message = "Power on reset";break;
    case 3  : reset_reason_message = "Software reset digital core";break;
    case 4  : reset_reason_message = "Legacy watch dog reset digital core";break;
    case 5  : reset_reason_message = "Deep Sleep reset digital core";break;
    case 6  : reset_reason_message = "Reset by SLC module, reset digital core";break;
    case 7  : reset_reason_message = "Timer Group0 Watch dog reset digital core";break;
    case 8  : reset_reason_message = "Timer Group1 Watch dog reset digital core";break;
    case 9  : reset_reason_message = "RTC Watch dog Reset digital core";break;
    case 10 : reset_reason_message = "Instrusion tested to reset CPU";break;
    case 11 : reset_reason_message = "Time Group reset CPU";break;
    case 12 : reset_reason_message = "Software reset CPU";break;
    case 13 : reset_reason_message = "RTC Watch dog Reset CPU";break;
    case 14 : reset_reason_message = "for APP CPU, reseted by PRO CPU";break;
    case 15 : reset_reason_message = "Reset when the vdd voltage is not stable";break;
    case 16 : reset_reason_message = "RTC Watch dog reset digital core and rtc module";break;
    default : reset_reason_message = "NO_MEAN";
  }
  return reset_reason_message;
}

