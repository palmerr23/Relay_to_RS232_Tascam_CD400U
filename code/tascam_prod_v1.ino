/* TASCAM CD400U <-> Soundcraft RM105 Automation
 * Raspberry Pi Pico
 * Soundcraft provides separate contact closures for START and STOP. GDR implements START pulses only . 
 * Assume automation inputs are already debounced in hardware. Automation inputs are edge-triggered.
 * CDP reports mechanism status and play mode when prompted.
 * Time out (CDP is oFF) when multiple prompts get no response.
 * Set SINGLE PLAY mode and turns off RESUME mode on wake-up.  
 * If option 1 is jumpered, reset to SINGLE PLAY if changed by user.
 * Basic processing:
 * Fast:
 *  Convert incoming Soundcraft automation signal(s) (change of start/stop relays) to CDP control messages
 * Medium:
 *  Update LEDs
 * Slow:
 *  Regularly prompt to see if unit is online
 *  Set Single Play mode - as per Option 0

 * Options:
 *  0 (1 on PCB): Linked: Reset to SINGLE PLAY if play mode changes (by user). 
                  Open: Set play mode to SINGLE on CDP coming online (power on detected or recovery after timeout), allow user changes to Play Mode.
 *  1 (2 on PCB): Open: Stop input ignored. 
                  Linked: Start and Stop ennabled. 

 * Auto Power Saving should be disabled on the machine (not available as serial command)
*/

bool debug = true;    // debug level 
#define N_UNITS   2   // CDPs being controlled
#define N_OPTIONS 2   // option jumpers on PCB
#define MSGLEN   12   // longest control message (TRACK TIME). Longer messages will be truncated
#define SLOW_PROCESS 1000  // milliseconds
#define MED_PROCESS  1000 
#define FAST_PROCESS  150  // 100 mS minimum between commands (Sect 3.3)
#define TIMEOUT     10000  // mS (> 10s) no message received
#define PROMPT_DELAY   20  // (2s) prompt every N loops 

#define BAUD_RATE 9600  // 9600 for production
#define TX1 0   // UART pins
#define RX1 1
#define TX2 8
#define RX2 9
#define TX3 19
#define RX3 18
#define OPTION1 20
#define OPTION2 21

//#define CMD_LEN      2    // all commands are 2 bytes (+ 0 .. 12 bytes data)
#define MSG_LEN     12    // some messages are longer.
enum stateMachine_t{IDLE, INMESSAGE, DONE};
enum play_mode_t {CONTINUOUS = 0, SINGLE = 1, RANDOM = 6, NOT_KNOWN = 3};

enum cmds_t {STOP = 0, PLAY = 1, PLAY_MODE = 2, PLAY_MODE_SENSE = 3, MECH_STATUS = 4}; // to player
enum mecha_status_t {NO_MEDIA = 0x00, EJECTING = 0x01, STOPPED = 0x10, PLAYING = 0x11, READY = 0x12, UNKNOWN = 0xFF};
//enum returns_t {PLAY_MODE_RET = 3,  MECH_STATUS_RET = 4, POWER_ON_RET = 5}; // from player ERRORSENSE_RET = 5,

struct CDP {
  // pin definitions
  Stream *strm;
  uint8_t start, stop;  // automation signal pins
  uint8_t play_LED, mode_LED, on_LED; // LED pins
  // CDP 
  bool online;
  mecha_status_t mecha_state; // mech state
  play_mode_t play_mode;      // play mode
//  cmds_t last_cmd;            // do we need this (see .command)
  uint32_t last_msg_recv;     // millis when last message from CDP
  int since_last_prompt_sent; // cycles since we last sent a prompt
  stateMachine_t msg_state;   // incoming message
  int msg_len;
  char msg_string[MSG_LEN];   // stripped of leading LF, ID byte and trailing CR
  uint8_t command;
  // automation
  bool last_start, last_stop; // last known state of automation inputs (active low)
} cdp[N_UNITS] = 
  {
    {&Serial1, 15, 14, 11, 12, 13, //               
      false, UNKNOWN, NOT_KNOWN, 0, 0, IDLE, 0, "", 0, false, true},
    {&Serial2, 6, 5, 2, 3, 4,  //  
      false, UNKNOWN, NOT_KNOWN, 0, 0, IDLE, 0, "", 0, false, true}   
  }; 

struct options {
  uint8_t pin;
  bool value;
} option[N_OPTIONS] = {
                      {OPTION1, true}, // reset to single play if changed after switch on
                      {OPTION2, true}  // START automation only. Ignore STOP inputs
                      };

#define ID            0x30 // command ID byte
#define CMD_DESC_LEN  16
#define COMMANDS      6 // subset of command set
// first five are actively used commands, rest are for recognition
struct command_s {
  uint8_t cmd; // 2 ascii HEX chars -> one byte. 0 == no cmd required, initiated by CDP.
  uint8_t response; // expected cmd response from CDP (cmd + 0x80). 0 == no response expected
  uint8_t returnLen; // number of bytes expected. 
  char cmd_string[CMD_DESC_LEN];
} command[COMMANDS]{
        {0x10, 0, 0, "STOP"}, // stop playY
        {0x12, 0, 0, "PLAY"},  // start play
        {0x4D, 0, 0, "SET PLAY MODE"}, // set play mode
        {0x4E, 0xCE, 1, "PLAY MODE"}, // request current play mode
        {0x50, 0xD0, 1, "MECH STATUS"}, // request playing/stopped etc
        {0, 0xF4, 0, "POWER ON"}  // machine has been turned on
};

// commands
// message format is the same for send and receive
// char {LF, '0', message as ASCII chars, CR}; // HEX data is CAPITALISED
// CDP repsonse messages are sense messages + 0x80
#define CR '\r'
#define LF '\n'
char play[]           = {'\n', '0', '1', '2', '\r', '\0'}; // PLAY
char stop[]           = {'\n', '0', '1', '0', '\r', '\0'}; // STOP
char playModeSense[]  = {'\n', '0', '4', 'E', '\r', '\0'}; 
char mechaSense[]     = {'\n', '0', '5', '0', '\r', '\0'}; 
char playSetSingle[]  = {'\n', '0', '4', 'D', '0', '1', '\r', '\0'}; // SINGLE MODE
char resumeOff[]      = {'\n', '0', '3', '4', '0', '0', '\r', '\0'}; // resume mode off
//char playModeReturn[] = {'\n', '0', 'C', 'E', '0', '0', '\r', '\0'}; // status in chars 4 & 5
//char playStandbyMode[]   = {'\n', '0', '1', '4', '\r', '\0'}; // playback standby mode (stop unit powering down?)
//char comingOnline[]  = {'\n', '0', 'F', '4', '\r', '\0'}; // coming online
//char mechaReturn[] = {'\n', '0', 'D', '0', '0', '0', '\r', '\0'}; // status in chars 4 & 5

// option flags
bool startOnly = true;
bool resetSingle = false;

void setup() 
{
  int i;
  Serial.begin(115200);
    while(!Serial & millis() < 10000)
      delay(100);
    Serial.println("CD-400U Automation");

  // enable ports for three CD players
  Serial1.setRX(RX1); // can't use pointers, as Stream doesn't map hardware control
  Serial1.setTX(TX1);
  Serial1.begin(BAUD_RATE);

  Serial2.setRX(RX2);
  Serial2.setTX(TX2);
  Serial2.begin(BAUD_RATE);

  // pins already set by constructor
//  Serial3.begin(9600);

  // options pins - only tested on startup
  for(i = 0; i < N_OPTIONS; i++)
  {
    pinMode(option[i].pin, INPUT_PULLUP);
    delay(10);
    option[i].value = !digitalRead(option[i].pin); // jumpered = LOW
  }  
// debug:
//[0].value = true;
//option[1].value = true; // active low
  resetSingle = !option[0].value;
  startOnly   =  option[1].value;

  // set up the automation pins and LED drivers 
  for(i = 0; i < N_UNITS; i++)
  {
    pinMode(cdp[i].start, INPUT_PULLUP);
    pinMode(cdp[i].stop, INPUT_PULLUP);

    pinMode(cdp[i].play_LED, OUTPUT);
    pinMode(cdp[i].mode_LED, OUTPUT);
    pinMode(cdp[i].on_LED, OUTPUT);
  }

  printStatus("Setup", 0);
  printStatus("Setup", 1);
}

uint32_t timer_s = 0, timer_f = 0, timer_m = 0;
uint8_t pollItem = 0;
#define  POLLITEMS 3
void loop() 
{ 
  
  for(int i = 0 ; i < N_UNITS; i++)
  {
    getMessage(i); // read available characters from CDPs
  }
 
  // the response may come in a later cycle
  if(millis() > timer_f + FAST_PROCESS)
  {
    timer_f = millis();
    // sense incoming automation state
    // take action if changes detected  
    for(int i = 0; i < N_UNITS; i++)
    {
        processAutomation(i); //  Soundcraft start/stop changes
        if(cdp[i].msg_state == DONE) // got a complete message
          processMessage(i);  // set SINGLE PLAY if needed,  start/stop/online lEDs        
    }
  }

  if(millis() > timer_m + MED_PROCESS)
  {
    timer_m = millis();


  }
  

  // *** don't flood!
  if(millis() > timer_s + SLOW_PROCESS)
  {
    timer_s = millis();
    switch(pollItem)
    {
      case 0:
        checkPlayMode(); 
        break;
      case 1:
        checkMecha();
        break;
      default:
        //printStatus("Timer", 0);
        //printStatus("Timer", 1);
        // message response timeout - assume offline
        for(int i = 0; i < N_UNITS; i++)
          if(cdp[i].last_msg_recv < millis() - TIMEOUT)
          {
            Serial.printf("Timeout %i : %i\n", i, cdp[i].last_msg_recv);
            cdp[i].online = false;
            cdp[i].mecha_state = UNKNOWN;      
          }
        break;
        //keepOn(); // does not keep the unit on
        //Serial.print(" **KO** ");
      }
    setLEDs();
    pollItem = ++pollItem % POLLITEMS;
  }
}

// state variable machine to decode input strings
// just parse the message and return
stateMachine_t getMessage(int unit)
{
  char in;  
  int chrs = 0;
  Stream *serialPort = cdp[unit].strm;
 
    // may not read the entire message in a single call
    while(serialPort->available())
    {
      chrs++;
      in = serialPort->read();
      switch (in)
      {
        case LF: // message start
          cdp[unit].msg_state = INMESSAGE;
          cdp[unit].msg_len = 0;
          cdp[unit].command = 0;
          break;
        case CR:  // message end
          cdp[unit].msg_state = DONE;
          // check for initial ID marker
          if(cdp[unit].msg_string[0] != 0x30)
          {
            cdp[unit].msg_len = 0;
            cdp[unit].msg_state = IDLE; // wait for next block to start
            cdp[unit].command = 0;            
          }
          cdp[unit].msg_string[cdp[unit].msg_len] = '\0'; // terminate the command string

          cdp[unit].command = atoh2(&cdp[unit].msg_string[1]);  
          //Serial.printf("Got message unit %i CMD '%s'\n", unit, cdp[unit].msg_string);
          //cdp[unit].online = true;
          break;
        default: // message chars (0x30 .... )
          if((cdp[unit].msg_state == INMESSAGE) && (cdp[unit].msg_len < MSG_LEN)) // dump out of sequence characters and extra-long message tails
          {
            cdp[unit].msg_string[cdp[unit].msg_len] = in;
            cdp[unit].msg_len++;
          }
      }
    }
    //if(cdp[unit].msg_state == INMESSAGE)
     // inbuf[unit][cnt[unit]++] = in;

    // no characters, reset ONLINE status after TIMEOUT cycles
    if(chrs)
      cdp[unit].last_msg_recv = millis(); 

  return cdp[unit].msg_state;
}

// if complete message, parse and execute
void processMessage(int unit)
{
  if(!cdp[unit].msg_state == DONE)  // nothing to process yet
    return; 
  // on_line (any message received)
  if(!cdp[unit].online) // was off, so reset to single play
  {
    cdp[unit].strm->write(playSetSingle);
    delay(150);
    cdp[unit].strm->write(resumeOff);
  }
  cdp[unit].online = true; // got a message, so now online
  cdp[unit].last_msg_recv = millis(); 

  // search table for message type
  int cmdIndex;
  int val;
  for(cmdIndex = 0; cmdIndex < COMMANDS; cmdIndex++)
    if(cdp[unit].command == command[cmdIndex].response)
      break;
 
  //Serial.printf("\nProc message from CDP %i:\n", unit);
  printMsg(unit, cmdIndex);

  switch (cdp[unit].command)
  {
    case 0xF4 : // machine coming online
      cdp[unit].online = true;
      cdp[unit].strm->write(playSetSingle);
      delay(150);
      cdp[unit].strm->write(resumeOff);
      //Serial.printf("******CDP %i has come online\n",unit);
      break;

    case 0xCE : // play mode return
      val = cdp[unit].play_mode = (play_mode_t)atoh2(&cdp[unit].msg_string[3]);
      //Serial.printf("Play mode recv [%s] is %i\n", cdp[unit].msg_string,val);
      break;

    case 0xD0 : // mech status return
      val = cdp[unit].mecha_state = (mecha_status_t)atoh2(&cdp[unit].msg_string[3]);
     Serial.printf("Mech state recv [%s] is %i\n", cdp[unit].msg_string, val);
      break;

    default: 
      //Serial.printf("Unknown recv response [%s] is 0x%02X\n", cdp[unit].msg_string, cdp[unit].command);
      break;    

    }

  cdp[unit].msg_state = IDLE; // after consumption
  //printStatus("Proc message: ", unit);
}

void printMsg(int unit, int cmdIndex)
{
  if(cmdIndex >= COMMANDS)
  {
   // Serial.printf("Unknown message '%s' unit %i cmdIndex %i, len %i\n", cdp[unit].msg_string, unit, cmdIndex, cdp[unit].msg_len);
    return;
  }
  Serial.printf("From CDP %i '%s': '%s'\n", unit, cdp[unit].msg_string, command[cmdIndex].cmd_string);
}

// if status is unknown send PLAY MODE STATUS request to a unit 
void checkPlayMode()
{
  for(int i = 0; i < N_UNITS; i++)
    // if was offline or playmode is unknown, prompt to see if now online. If resetSingle, check every cycle.
    if(!cdp[i].online || resetSingle || cdp[i].play_mode == NOT_KNOWN) 
    {
      // poll for a CDP coming online or read PLAY MODE status regularly
      cdp[i].strm->write(playModeSense);
    }
}

void checkMecha()
{
  for(int i = 0; i < N_UNITS; i++)
    if(cdp[i].online) // don't poll every time unless told to    
    {
      // poll for a CDP coming online: read PLAY MODE status
      //Serial.printf("Polling unit %i MECHA\n", i);
        cdp[i].strm->write(mechaSense);
    }
}

// *** Active low input ***
// needs to function with only a START button
void processAutomation(int unit)
{
  bool flag = false;
  bool temp;
    temp = !digitalRead(cdp[unit].start);
    if(cdp[unit].last_start == false && temp)  // newly closed input relay
    {     
      cdp[unit].strm->write(play);
      Serial.println("AUTO START PLAY");
      flag = true;
    }
    cdp[unit].last_start = temp;
    // ignore STOP automation signals if option(2) is jumpered
    if(!startOnly)
    {
      temp = !digitalRead(cdp[unit].stop);
      if(cdp[unit].last_stop == false && temp) // input low for stop
      {
        cdp[unit].strm->write(stop);
        Serial.println("AUTO STOP PLAY");
        flag = true;
      }
      cdp[unit].last_stop = temp;
    }
  if(flag)
    printStatus("Proc automation", unit);

}


void setLEDs()
{
  static bool flashLED;
  for(int i = 0; i < N_UNITS; i++)
  {
    digitalWrite(cdp[i].on_LED, cdp[i].online);
  //  digitalWrite(cdp[i].mode_LED, cdp[i].play_mode == SINGLE);
    switch(cdp[i].play_mode)
    {
      case SINGLE:
        digitalWrite(cdp[i].mode_LED, HIGH);
        break;
      case CONTINUOUS:
        digitalWrite(cdp[i].mode_LED,flashLED);
        break;
      default:
        digitalWrite(cdp[i].mode_LED,LOW);
    }
    switch (cdp[i].mecha_state)
    {
      case PLAYING:
      digitalWrite(cdp[i].play_LED, HIGH);  
        break;
      case READY: // paused = flashing
      case STOPPED: // media inserted = flashing
        digitalWrite(cdp[i].play_LED, flashLED); 

        break;
      default:
        digitalWrite(cdp[i].play_LED, LOW);   
    }
  }
          flashLED = !flashLED;
}

// ascii to hex
int atoh(char x)
{
  if(x <= '9')
    return x - '0';
  return 10 + toupper(x) - 'A'; 
}

// two hex ascii characters to int MSB first
int atoh2(char *msg)
{
  return (atoh(*msg) << 4) + atoh(*(msg+1));
}

void printStatus(const char *msg, int unit)
{
  Serial.printf("Status '%s':\n", msg);
  Serial.printf("  Unit %i is %s\n", unit, (cdp[unit].online) ? "ONLINE" : "OFFLINE");
  Serial.printf("  Mech status is %i \n", cdp[unit].mecha_state); //,  mecha_string[cdp[unit].mecha_state]
  Serial.printf("  Play mode is %i\n", cdp[unit].play_mode); //,  mecha_string[cdp[unit].play_mode]);
  Serial.printf("  Play status is start %i, stop %i\n", cdp[unit].last_start, cdp[unit].last_stop); 
}
