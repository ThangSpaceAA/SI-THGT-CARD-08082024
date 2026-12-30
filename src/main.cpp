#include <Arduino.h>
#include <EEPROM.h>
#include <SPI.h>
#include <bsp_config.h>
#include <mspSerial.h>
#include <IWatchdog.h>

#include "flash.h"

#define setPin(n) digitalWrite(n, HIGH)
#define clearPin(n) digitalWrite(n, LOW)

/**
 * @brief Khai bao OOP
 *
 */
HardwareSerial debugComPort(DEBUG_RX_PIN, DEBUG_TX_PIN);
HardwareSerial cardComPort(CARD_RX_PIN, CARD_TX_PIN);
mspSerial cardCom(&cardComPort, 115200);

#define debug(condition, fmt, ...)           \
  do                                         \
  {                                          \
    if (condition)                           \
      debugComPort.printf(fmt, __VA_ARGS__); \
  } while (0)

//------------------------------------------------------------------------------------

#pragma region KHAI BAO HAM MACRO
/**
 * @brief Khai bao macro ham
 *
 */

/**
 * @brief Ham ghi bo nho
 *
 * @param pos vi tri
 * @param dat du lieu
 * @param siz kich thuoc
 */
void mtfc_read_eeprom_api(uint8_t pos, uint8_t *dat, uint16_t siz);

/**
 * @brief Ham doc bo nho
 *
 * @param pos vi tri
 * @param dat du lieu
 * @param siz kich thuoc
 */
void mtfc_write_eeprom_api(uint8_t pos, uint8_t *dat, uint16_t siz);

/**
 * @brief Ham dieu khien trang lai led bao
 *
 */
void mtfc_led_processing(void);

/**
 * @brief Ham doc  cai dat cua thiet bi
 *
 */
int8_t mtfc_memory_startup_load(void);

/**
 * @brief Chon card vao che do cmd
 * [true] selected
 */
bool mtfc_hardware_select_card(void);

/**
 * @brief Doc che do hoat dong cua CPU
 *
 */
void mtfc_read_mode_active(void);

/**
 * @brief Ham callback sau khi du lieu cong giao tiep nhan du farme truyen
 *
 */
void mtfc_card_com_event_handler(void);

/**
 * @brief Doc trang thai ngo ra
 *
 * @return uint8_t
 */
uint8_t mtfc_read_sensor(void);

/**
 * @brief xuat du lieu ra phan cung
 *
 * @param dat vung du lieu
 * @param config cai dat
 */
void mtfc_output_buffer_to_hardware(type_mtfc_card_data_t *dat, type_one_cardConfig_t *config);

/**
 * @brief Xuat du lieu ra phan cung
 *
 * @param dat du lieu xuat ra
 */
void mtfc_output_hardware(uint8_t dat);

/**
 * @brief Tat ngo ra card cong suat
 *
 */
void mtfc_output_off(void);

/**
 * @brief Ham xu lieu tu cpu gui den
 *
 */
void mtfc_card_data_processing(void);

/**
 * @brief Doc cam bien ngo ra va tim loi
 *
 */
void mtfc_sensor_detect_processing(type_mtfc_workbase_t *mtfc_wk);

/**
 * @brief Ham timeout ket noi card voi cpu chinh
 *
 * @return int8_t #0 error
 */
int8_t mtfc_detect_lost_control_signal(void);
/**
 * @brief Ham xuat ngo ra re phai
 */
void mtfc_output_right(uint8_t dat);
/**
 * @brief Khoi tao flash
 * Write, Read flash
 * @param addr dia chi o nho
 * @param buf du lieu
 * @param len do dai du lieu
 */

void settings_storage(void);
//------------------------------------------------------------------------------------
#pragma endregion

#pragma region KHAI BAO CAC BIEN
/**
 * @brief Khai bao cac bien
 *
 */
// Bien trang thai lam viec cua cpu
volatile cardWorkingState_t cardWorkingState = ACTIVE_STATE;
// Bien luu cau hinh card
type_one_cardConfig_t mtfc_card_config;
// Bien danh dau card duoc cau hinh hay chua
bool mtfc_card_installed = false;
// Bien luu du lieu dieu khien
type_cardDataInOut_t cardData;
// Bien luu phan hoi phan cung
type_cardDataInOut_t cardDataSensor;
// Bien xu ly chuong trinh
type_sysFlag_t mtfc_sys_flag;
// Bien luu du lieu tu CPU gui xuong
type_mtfc_card_data_t mtfc_card_data_ouput;
// XVD 49 byte: sau 17 byte tin hieu va 8 byte RTC la 8 giay dem theo tuyen.
static uint8_t phaseSeconds[MAX_SIDE];
static bool crossingFrame;
// Bien luu qua trinh lam viec
type_mtfc_workbase_t mtfc_wk;


static uint32_t lastXvdMs;
static bool xvdOnline;
static uint32_t led_status_delay_count;
volatile uint8_t led_active_state = 0;
type_sensor_pkg_t mtfc_sensor_pkg;
type_check_pkg_t mtfc_check_pkg;
uint32_t flag_red = 0;
//------------------------------------------------------------------------------------
#pragma endregion

#pragma region CAC HAM CHINH
void mtfc_startup_config(void)
{
  // Port output configuration
  pinMode(OUT_GREEN_GATE, OUTPUT);
  pinMode(OUT_YELLOW_GATE, OUTPUT);
  pinMode(OUT_RED_GATE, OUTPUT);
  pinMode(OUT_WALKING_GREEN_GATE, OUTPUT);
  pinMode(OUT_WALKING_RED_GATE, OUTPUT);
  pinMode(OUT_OP1_GATE, OUTPUT);
  pinMode(OUT_OP2_GATE, OUTPUT);
  pinMode(OUT_OP3_GATE, OUTPUT);
  // Port input configuration
  pinMode(FB_GREEN_GATE, INPUT_PULLUP);
  pinMode(FB_YELLOW_GATE, INPUT_PULLUP);
  pinMode(FB_RED_GATE, INPUT_PULLUP);
  pinMode(FB_WALKING_GREEN_GATE, INPUT_PULLUP);
  pinMode(FB_WALKING_RED_GATE, INPUT_PULLUP);
  pinMode(FB_OP1_GATE, INPUT_PULLUP);
  pinMode(FB_OP2_GATE, INPUT_PULLUP);
  pinMode(FB_OP3_GATE, INPUT_PULLUP);
  // Select pin configuration
  pinMode(CS_CARD_GATE, INPUT);
  // Led pin configuration
  pinMode(LED_STATUS_GATE, OUTPUT);
  // Type pin configuration
  pinMode(TYPE_CARD_GATE, INPUT);
  // Tat tat ca output
  mtfc_output_off();
  digitalWrite(OUT_OP1_GATE, LOW);
  debugComPort.begin(115200);
  cardComPort.begin(115200);
  if (digitalRead(TYPE_CARD_GATE) == AC_TYPE_CARD)
  {
    mtfc_wk.card_type = AC_TYPE;
  }
  else
  {
    mtfc_wk.card_type = DC_TYPE;
  }
  debug(MAIN_DEBUG, "\r\nCard finish config hardware!\r\n[%s]", (mtfc_wk.card_type == AC_TYPE) ? "AC TYPE" : "DC TYPE");
}

void mtfc_flash_statup_led()
{
  for (uint8_t i = 0; i < 10; i++)
  {
    digitalWrite(LED_STATUS_GATE, !digitalRead(LED_STATUS_GATE));
    delay(50);
  }
}
void setup()
{
  SPI.setMISO(PB14);
  SPI.setMOSI(PB15);
  SPI.setSCLK(PB13);

  mtfc_startup_config();

  settings_storage();

  mtfc_flash_statup_led();
  if (mtfc_memory_startup_load() != -1)
  {
    mtfc_card_installed = true;
  }
  cardCom.attachInterupt(mtfc_card_com_event_handler);

  digitalWrite(LED_STATUS_GATE, HIGH);

  debug(MAIN_DEBUG, "\r\nsn setup: %s\r\nimei setup: %ld\r\nphase: %d\r\nis railway enable setup: %d\r\nis dependent enable: %d\r\ntime dephent delay: %d",
        mtfc_card_config.sn,
        mtfc_card_config.imei,
        mtfc_card_config.phase,
        mtfc_card_config.is_railway_enabled,
        mtfc_card_config.is_dependent_phase,
        mtfc_card_config.time_delay_dependent_phase);
  IWatchdog.begin(10000000);
}

/**
 * @brief Chan led trang thai hoat dong
 * [soild]: cmd mode
 * [fast flash 200ms]: no config
 * [slow flash 1s]: active mode
 */
uint32_t mill_cnt = millis();
uint8_t cnt = 0;
void loop()
{
  mtfc_sensor_detect_processing(&mtfc_wk);
  mtfc_read_mode_active();
  mtfc_led_processing();
  cardCom.isr_event();
  mtfc_card_data_processing();
  if (mtfc_detect_lost_control_signal() != 0)
  {
    mtfc_output_off();
  }
  else
  {
    // Xuat du lieu ra card
    if (mtfc_sys_flag.is_out_data_to_output)
    {
      mtfc_output_buffer_to_hardware(&mtfc_card_data_ouput, &mtfc_card_config);
      mtfc_sys_flag.is_out_data_to_output = false;
      led_active_state = mtfc_card_data_ouput.pair_signal;
    }
  }
  if (xvdOnline && flag_red)
    digitalWrite(OUT_RED_GATE, 1);
  IWatchdog.reload();
}

int8_t mtfc_detect_lost_control_signal(void)
{
  // Latch loss until a valid XVD frame, including after another millis wrap.
  if (!xvdOnline || uint32_t(millis() - lastXvdMs) >= (TIME_OUT_CONNECTIONS + 1UL) * 1000UL)
  {
    xvdOnline = false;
    mtfc_sys_flag.is_out_data_to_output = false;
    return -1;
  }
  return 0;
}

#pragma endregion

#pragma region XU LY DETECT LOI NGO ra
static void appendSensorMessage(const char *text)
{
  // Keep the 48-byte wire format. The bit mask still records every fault.
  char *dst = mtfc_sensor_pkg.sms;
  const size_t capacity = sizeof(mtfc_sensor_pkg.sms);
  size_t pos = 0;
  while (pos < capacity - 1 && dst[pos]) ++pos;
  while (pos < capacity - 1 && *text) dst[pos++] = *text++;
  dst[pos] = 0;
}

void mtfc_sensor_detect_processing(type_mtfc_workbase_t *mtfc_wk)
{
  // static uint32_t mill_printf_out = 0;
  if (mtfc_sys_flag.is_enable_process_readSensor)
  {
    if (millis() - mtfc_wk->mill_time_get_sample >= 1000)
    {
      mtfc_sys_flag.is_enable_process_readSensor = false;
      mtfc_wk->sensor_readback = mtfc_read_sensor();

      // Neu tat ca cac ngo ra dieu = 0 nghia la CPU dang tat
      if (mtfc_wk->sensor_readback == 0x00)
      {
        return;
      }
      // Do tim su khac biet giua tin hieu xuat ra va gia tri cam bien doc ve
      if (mtfc_wk->sensor_readback != mtfc_wk->output_data) //<<--------------------Co loi xay ra
      {
        // Check pin
        uint8_t out = mtfc_wk->output_data;
        uint8_t read = mtfc_wk->sensor_readback;
        memset((char *)&mtfc_sensor_pkg.sms, '\0', sizeof(mtfc_sensor_pkg.sms));
        if (read == 0x00)
        {
          debug(ERROR_DEBUG, "\r\n%s", "Power turn off");
          // return;
        }
        mtfc_sensor_pkg.mask_output = 0;
        mtfc_sys_flag.is_error_output = true;
        appendSensorMessage("Error");
        // Green gate
        if (bitRead(out, GREEN_BIT))
        {
          if (bitRead(read, GREEN_BIT) == 0)
          {
            appendSensorMessage(",Green:dead");
            bitSet(mtfc_sensor_pkg.mask_output, GREEN_BIT);
          }
        }
        else
        {
          if (bitRead(read, GREEN_BIT) == 1)
          {
            appendSensorMessage(",Green:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, GREEN_BIT);
          }
        }
        // Yellow gate
        if (bitRead(out, YELLOW_BIT))
        {
          if (bitRead(read, YELLOW_BIT) == 0)
          {
            appendSensorMessage(",Yellow:dead");
            bitSet(mtfc_sensor_pkg.mask_output, YELLOW_BIT);
          }
        }
        else
        {
          if (bitRead(read, YELLOW_BIT) == 1)
          {
            appendSensorMessage(",Yellow:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, YELLOW_BIT);
          }
        }
        // Red gate
        if (bitRead(out, RED_BIT))
        {
          if (bitRead(read, RED_BIT) == 0)
          {
            appendSensorMessage(",Red:dead");
            bitSet(mtfc_sensor_pkg.mask_output, RED_BIT);
          }
        }
        else
        {
          if (bitRead(read, RED_BIT) == 1)
          {
            appendSensorMessage(",Red:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, RED_BIT);
          }
        }
        // WG gate
        if (bitRead(out, WALKING_GREEN_BIT))
        {
          if (bitRead(read, WALKING_GREEN_BIT) == 0)
          {
            appendSensorMessage(",Walking green:dead");
            bitSet(mtfc_sensor_pkg.mask_output, WALKING_GREEN_BIT);
          }
        }
        else
        {
          if (bitRead(read, WALKING_GREEN_BIT) == 1)
          {
            appendSensorMessage(",Walking green:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, WALKING_GREEN_BIT);
          }
        }
        // WR gate
        if (bitRead(out, WALKING_RED_BIT))
        {
          if (bitRead(read, WALKING_RED_BIT) == 0)
          {
            appendSensorMessage(",Walking red:dead");
            bitSet(mtfc_sensor_pkg.mask_output, WALKING_RED_BIT);
          }
        }
        else
        {
          if (bitRead(read, WALKING_RED_BIT) == 1)
          {
            appendSensorMessage(",Walking red:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, WALKING_RED_BIT);
          }
        }
        // OP1 gate
        if (bitRead(out, OP1_BIT))
        {
          if (bitRead(read, OP1_BIT) == 0)
          {
            appendSensorMessage(",Option 1:dead");
            bitSet(mtfc_sensor_pkg.mask_output, OP1_BIT);
          }
        }
        else
        {
          if (bitRead(read, OP1_BIT) == 1)
          {
            appendSensorMessage(",Option 1:short circuit");
            bitSet(mtfc_sensor_pkg.mask_output, OP1_BIT);
          }
        }
      }
      else //<<--------------------Khong co loi
      {
        mtfc_sys_flag.is_error_output = false;
        mtfc_sensor_pkg.mask_output = 0;
        memset((char *)&mtfc_sensor_pkg.sms, '\0', sizeof(mtfc_sensor_pkg.sms));
        appendSensorMessage("OK");
      }
      mtfc_wk->mill_time_get_sample = millis();
    }
  }
  // Yeu cau lay du lieu detect ngo ra cua card
  if (mtfc_sys_flag.is_request_get_sensor)
  {
    mtfc_sys_flag.is_request_get_sensor = false;
    if (mtfc_check_pkg.imei != mtfc_card_config.imei)
    {
      return;
    }
    if (mtfc_check_pkg.phase != mtfc_card_config.phase)
    {
      return;
    }
    // Xu ly gui du lieu thong bao loi 1 lan
    if (mtfc_sensor_pkg.mask_output == 0) // KHONG CO LOI
    {
      // if (mtfc_wk->error_cash[0])
      //{
      for (uint8_t i = 0; i < 10; i++)
      {
        mtfc_wk->error_cash[i] = 0;
      }
      // s }
      mtfc_sensor_pkg.phase = mtfc_card_config.phase;
      mtfc_sensor_pkg.imei = mtfc_card_config.imei;
      // cardCom.send_struct(MSP_CARD_DATA_SENSOR, (uint8_t *)&mtfc_sensor_pkg, sizeof(type_sensor_pkg_t));
    }
    else // CO LOI NGO RA
    {
      uint8_t error_check_cash = 0;
      for (uint8_t i = 0; i < 10; i++)
      {
        if (mtfc_sensor_pkg.mask_output == mtfc_wk->error_cash[i])
          error_check_cash = 1;
      }
      debug(ERROR_DEBUG, "\r\nerror check cash[%d]", error_check_cash);
      if (error_check_cash) // LOI DA TON TAI
      {
        memset((char *)&mtfc_sensor_pkg.sms, '\0', sizeof(mtfc_sensor_pkg.sms));
        appendSensorMessage("unchanged");
        mtfc_sensor_pkg.phase = mtfc_card_config.phase;
        mtfc_sensor_pkg.imei = mtfc_card_config.imei;
        // cardCom.send_struct(MSP_CARD_DATA_SENSOR, (uint8_t *)&mtfc_sensor_pkg, sizeof(type_sensor_pkg_t));
      }
      else // LOI MOI PHAT SINH
      {
        for (uint8_t i = 0; i < 10; i++)
        {
          if (mtfc_wk->error_cash[i] == 0)
          {
            mtfc_wk->error_cash[i] = mtfc_sensor_pkg.mask_output;
            break;
          }
        }
        mtfc_sensor_pkg.phase = mtfc_card_config.phase;
        mtfc_sensor_pkg.imei = mtfc_card_config.imei;
        // cardCom.send_struct(MSP_CARD_DATA_SENSOR, (uint8_t *)&mtfc_sensor_pkg, sizeof(type_sensor_pkg_t));
      }
    }
    debug(ERROR_DEBUG, "\r\nms:[%s]-%02X", mtfc_sensor_pkg.sms, mtfc_sensor_pkg.mask_output);
  }
}
#pragma endregion

#pragma region XU LY DU LIEU NHAN DUOC

// These requests run in loop(), never in a UART interrupt. Keep each
// configuration until its own Flash verification and ACK have completed.
static_assert(sizeof(type_one_cardConfig_t) == 41, "MSP card config size");
static_assert(sizeof(type_mtfc_card_data_t) == 17, "MSP lamp prefix size");

struct ConfigRequest {
  uint8_t cmd;
  uint32_t selection;
  type_one_cardConfig_t data;
};

static constexpr uint8_t queueCapacity = MAX_SIDE;
static ConfigRequest configQueue[queueCapacity];
static uint8_t queueHead, queued;
static uint32_t selection;
static bool storageAvailable;
static bool flashVerified;
static uint8_t phaseDelay[MAX_SIDE + 1];
static bool delayKnown[MAX_SIDE + 1];
enum class SaveState { Idle, Erasing, Programming };
static SaveState saveState;
static uint32_t operationStarted;

static bool selected()
{
  return cardWorkingState == CMD_STATE && digitalRead(CS_CARD_GATE) == LOW;
}

static bool validIdentity(const type_one_cardConfig_t &record)
{
  return record.imei != 0 && record.imei != UINT32_MAX &&
         record.sn[0] == 'S' && record.sn[1] == 'i' &&
         memchr(record.sn, 0, sizeof(record.sn)) != nullptr;
}

static bool currentSelection(const ConfigRequest &request)
{
  return request.selection == selection && selected();
}

static void enqueue(uint8_t cmd, const type_one_cardConfig_t &data)
{
  if (queued == queueCapacity) {
    // Never evict an earlier write or send a reply to a broadcast.
    if (cmd == MSP_CARD_WRITE_CONFIG && selected())
      cardCom.send_byte(MSP_CARD_FB_CONFIG, 255);
    return;
  }
  ConfigRequest &r = configQueue[(queueHead + queued) % queueCapacity];
  r.cmd = cmd;
  r.selection = selection;
  r.data = data;
  ++queued;
}

static void finishRequest(bool ok)
{
  const ConfigRequest &r = configQueue[queueHead];
  if (r.cmd != MSP_CARD_READ_CONFIG) {
    if (ok) {
      mtfc_card_config = r.data;
      mtfc_card_installed = r.data.phase >= 1 && r.data.phase <= MAX_SIDE;
      flashVerified = true;
    }
    if (r.cmd != CMD_MASTER_TO_SLAVE_TIME_SETTING && currentSelection(r))
      cardCom.send_byte(MSP_CARD_FB_CONFIG, ok ? r.data.phase : 255);
  }
  queueHead = (queueHead + 1) % queueCapacity;
  --queued;
  saveState = SaveState::Idle;
}

void mtfc_card_data_processing(void)
{
  if (!queued) return;
  ConfigRequest &r = configQueue[queueHead];

  // Poll instead of blocking XVD reception during sector erase/program.
  if (saveState != SaveState::Idle) {
    if (!SerialFlash.ready()) {
      if (millis() - operationStarted >= 2000U) {
        storageAvailable = false;
        finishRequest(false);
      }
      return;
    }
    if (saveState == SaveState::Erasing) {
      SerialFlash.write(ADDR_STORAGE_INFO_CARD, &r.data, sizeof(r.data));
      operationStarted = millis();
      saveState = SaveState::Programming;
      return;
    }
    type_one_cardConfig_t actual = {};
    SerialFlash.read(ADDR_STORAGE_INFO_CARD, &actual, sizeof(actual));
    finishRequest(memcmp(&actual, &r.data, sizeof(actual)) == 0);
    return;
  }

  if (r.cmd != CMD_MASTER_TO_SLAVE_TIME_SETTING && !currentSelection(r)) {
    finishRequest(false);
    return;
  }
  if (r.cmd == MSP_CARD_READ_CONFIG) {
    if (flashVerified && validIdentity(mtfc_card_config))
      cardCom.send_struct(MSP_CARD_READ_CONFIG, (uint8_t *)&mtfc_card_config, sizeof(mtfc_card_config));
    finishRequest(true);
    return;
  }
  if (!storageAvailable || !validIdentity(mtfc_card_config)) {
    finishRequest(false);
    return;
  }

  if (r.cmd == CMD_MASTER_TO_SLAVE_TIME_SETTING) {
    // CMD 51 is broadcast. Match the phase after earlier writes have committed.
    const uint8_t phase = r.data.phase;
    const uint8_t delayValue = r.data.time_delay_dependent_phase;
    phaseDelay[phase] = delayValue;
    delayKnown[phase] = true;
    if (mtfc_card_config.phase != phase) {
      finishRequest(false);
      return;
    }
    r.data = mtfc_card_config;
    r.data.time_delay_dependent_phase = delayValue;
  } else if (r.cmd == MSP_CARD_DELETE) {
    r.data = mtfc_card_config;
    r.data.phase = NO_CONFIG_PHASE;
  } else {
    // Main may reuse the previous card's SN/delay. Keep our identity and
    // prefer the delay already configured for this specific phase.
    memcpy(r.data.sn, mtfc_card_config.sn, sizeof(r.data.sn));
    if (delayKnown[r.data.phase])
      r.data.time_delay_dependent_phase = phaseDelay[r.data.phase];
    else if (r.data.phase == mtfc_card_config.phase)
      r.data.time_delay_dependent_phase = mtfc_card_config.time_delay_dependent_phase;
  }
  if (flashVerified && memcmp(&r.data, &mtfc_card_config, sizeof(r.data)) == 0) {
    finishRequest(true);
    return;
  }
  flashVerified = false;
  SerialFlash.eraseBlock(ADDR_STORAGE_INFO_CARD);
  operationStarted = millis();
  saveState = SaveState::Erasing;
}

void mtfc_card_com_event_handler(void)
{
  const uint8_t cmd = cardCom.getMSP();
  const uint8_t size = cardCom.payloadSize();
  type_one_cardConfig_t data = {};
  switch (cmd) {
  case MSP_CARD_WRITE_DATA:
    // Main_New adds 8 RTC bytes and 24 countdown bytes to the 17-byte prefix.
    if (size != sizeof(mtfc_card_data_ouput) && size != 49) return;
    if (!cardCom.readstruct((uint8_t *)&mtfc_card_data_ouput, sizeof(mtfc_card_data_ouput))) return;
    crossingFrame = false;
    memset(phaseSeconds, 0, sizeof(phaseSeconds));
    if (size == 49) {
      uint8_t rtc[8];
      if (!cardCom.readstruct(rtc, sizeof(rtc)) ||
          !cardCom.readstruct(phaseSeconds, sizeof(phaseSeconds))) return;
      const uint8_t marker = mtfc_card_data_ouput.pair_signal;
      crossingFrame = marker == 0xA5 || marker == 0x5A;
      if (crossingFrame) mtfc_card_data_ouput.pair_signal = marker == 0xA5;
    }
    lastXvdMs = millis();
    xvdOnline = true;
    mtfc_sys_flag.is_out_data_to_output = true;
    return;
  case MSP_CARD_CHECK_SENSOR:
    if (size != sizeof(mtfc_check_pkg)) return;
    cardCom.readstruct((uint8_t *)&mtfc_check_pkg, sizeof(mtfc_check_pkg));
    mtfc_sys_flag.is_request_get_sensor = true;
    return;
  case CMD_MASTER_TO_SLAVE_TIME_SETTING: {
    time_setting_t timing = {};
    if (size != sizeof(timing)) return;
    cardCom.readstruct((uint8_t *)&timing, sizeof(timing));
    if (!timing.phase || timing.phase > MAX_SIDE) return;
    data.phase = timing.phase;
    data.time_delay_dependent_phase = timing.time_delay_dependent_phase;
    break;
  }
  case MSP_CARD_WRITE_CONFIG:
    if (!selected() || size != sizeof(data)) return;
    cardCom.readstruct((uint8_t *)&data, sizeof(data));
    // A card selected accidentally must not transmit on the shared bus.
    if (data.imei != mtfc_card_config.imei) return;
    if (data.phase > MAX_SIDE || data.is_railway_enabled > 1 ||
        data.is_walking_enabled > 1 || data.is_dependent_phase > 1) {
      cardCom.send_byte(MSP_CARD_FB_CONFIG, 255);
      return;
    }
    break;
  case MSP_CARD_READ_CONFIG:
    if (!selected() || size != 1) return;
    break;
  case MSP_CARD_DELETE:
    if (!selected() || size > 1) return;
    break;
  default:
    return;
  }
  enqueue(cmd, data);
}
#pragma endregion

#pragma region CAC HAM KHAC
void mtfc_read_mode_active(void)
{
  static cardWorkingState_t cardWorkingStateOLD = NO_CONFIG_STATE;
  if (mtfc_hardware_select_card())
  {
    debug(MAIN_DEBUG, "%s\r\n","trang thai  cmd state");
    if (cardWorkingState != CMD_STATE) ++selection;
    cardWorkingState = CMD_STATE;
  }
  else if (mtfc_card_installed)
  {
    debug(MAIN_DEBUG, "%s\r\n","trang thai  active state");
    cardWorkingState = ACTIVE_STATE;
  }
  else
  {
    cardWorkingState = NO_CONFIG_STATE;
  }
  if (cardWorkingStateOLD != cardWorkingState)
  {
    debug(MAIN_DEBUG, "\r\ncardWorkingState : %d", cardWorkingState);
    cardWorkingStateOLD = cardWorkingState;
  }
}

bool mtfc_hardware_select_card(void)
{
  if (digitalRead(CS_CARD_GATE) != LOW) return false;
  // Debounce only the selection edge. Keep servicing UART while CS is held.
  if (cardWorkingState != CMD_STATE) delay(20);
  return digitalRead(CS_CARD_GATE) == LOW;
}

void mtfc_led_processing(void)
{
  static uint32_t led_status_time_count = 0;
  if (cardWorkingState == NO_CONFIG_STATE) // fast flash
  {
    if ((millis() - led_status_time_count) > FLASH_FAST_TIME)
    {
      digitalWrite(LED_STATUS_GATE, !digitalRead(LED_STATUS_GATE));
      led_status_time_count = millis();
    }
  }
  else if (cardWorkingState == ACTIVE_STATE) // slow flash
  {
    /*     if ((millis() - led_status_time_count) > FLASH_LOW_TIME)
    {
      digitalWrite(LED_STATUS_GATE, !digitalRead(LED_STATUS_GATE));
      led_status_time_count = millis();
    } */
    digitalWrite(LED_STATUS_GATE, !led_active_state);
  }
  else // soild
  {
    digitalWrite(LED_STATUS_GATE, LOW);
  }
}
#pragma endregion

#pragma region HAM LIEN QUAN BO NHO

int8_t mtfc_memory_startup_load(void)
{
  memset((uint8_t *)&cardData, 0, sizeof(type_cardDataInOut_t));
  memset((bool *)&mtfc_sys_flag, false, sizeof(type_sysFlag_t));
  memset((uint8_t *)&mtfc_card_config, 0, sizeof(type_one_cardConfig_t));
  memset((uint8_t *)&cardDataSensor, 0, sizeof(type_cardDataInOut_t));
  if (!storageAvailable) return -1;
  type_one_cardConfig_t saved = {};
  SerialFlash.read(ADDR_STORAGE_INFO_CARD, &saved, sizeof(saved));
  if (!validIdentity(saved))
  {
    // Never replace a provisioned identity on a damaged or partial read.
    const uint8_t *bytes = (const uint8_t *)&saved;
    for (size_t k = 0; k < sizeof(saved); ++k)
      if (bytes[k] != 0xff) return -1;
    memset(&saved, 0, sizeof(saved));
    // Only provision an erased record. Keep the existing 32-bit wire format.
    const volatile uint32_t *uid = reinterpret_cast<const volatile uint32_t *>(UID_BASE);
    const uint32_t words[] = {uid[0], uid[1], uid[2]};
    if (!(words[0] | words[1] | words[2]) ||
        (words[0] & words[1] & words[2]) == UINT32_MAX) return -1;
    uint32_t id = 2166136261u;
    for (uint32_t word : words)
      for (unsigned shift = 0; shift < 32; shift += 8)
        id = (id ^ uint8_t(word >> shift)) * 16777619u;
    if (id == 0 || id == UINT32_MAX) return -1;
    saved.imei = id;
    const char *kind = digitalRead(TYPE_CARD_GATE) == AC_TYPE_CARD ? "AC" : "DC";
    snprintf(saved.sn, sizeof(saved.sn), "Si-%s%08X", kind, (unsigned int)saved.imei);
    // A blank record is already erased.
    SerialFlash.write(ADDR_STORAGE_INFO_CARD, &saved, sizeof(saved));
    const uint32_t started = millis();
    while (!SerialFlash.ready()) {
      if (millis() - started >= 2000U) return -1;
    }
    type_one_cardConfig_t check = {};
    SerialFlash.read(ADDR_STORAGE_INFO_CARD, &check, sizeof(check));
    if (memcmp(&saved, &check, sizeof(saved)) != 0) return -1;
  }
  mtfc_card_config = saved;
  flashVerified = true;
  if ((mtfc_card_config.phase >= 1) && (mtfc_card_config.phase <= MAX_SIDE))
  {
    return 0;
  }
  return -1;
}

void mtfc_write_eeprom_api(uint8_t pos, uint8_t *dat, uint16_t siz)
{
  uint8_t temp = 0;
  uint16_t address = pos;
  while (siz--)
  {
    temp = *dat;
    delay(100);
    EEPROM.write(address++, temp);
    dat++;
  }
}

void mtfc_read_eeprom_api(uint8_t pos, uint8_t *dat, uint16_t siz)
{
  uint16_t address = pos;
  for (uint16_t i = 0; i < siz; i++)
  {
    *dat = EEPROM.read(address++);
    dat++;
  }
}
#pragma endregion

#pragma region HAM XUAT NHAP DU LIEU CARD

static uint8_t pedestrianBits(uint16_t seconds)
{
  if (seconds <= 3) return 1U << WALKING_RED_BIT;
  if (seconds <= 7 && (seconds & 1U)) return 0;
  return 1U << WALKING_GREEN_BIT;
}

void mtfc_output_buffer_to_hardware(type_mtfc_card_data_t *dat, type_one_cardConfig_t *config)
{
  uint8_t out = 0;
  if (config->phase >= 1 && config->phase <= 8)
  {
    out = dat->ouput[config->phase - 1];
    if (config->is_railway_enabled)
    {
      if (dat->ouput[config->phase - 1] != dat->mapping[config->phase - 1])
      {
        out = dat->mapping[config->phase - 1];
      }
    }
    const uint8_t remaining = phaseSeconds[config->phase - 1];
    // Cung tuyen nhung khac card: chi card gan di bo doi chop vang thanh do.
    const bool crossing = crossingFrame && config->is_walking_enabled == 1 &&
        remaining && (out == 0 || out == (1U << YELLOW_BIT));
    if (crossing) {
      out = (1U << RED_BIT) | pedestrianBits(remaining);
    } else if (!crossingFrame && config->is_dependent_phase && config->time_delay_dependent_phase &&
               out == dat->ouput[config->phase - 1]) {
      // Card phu thuoc con do trong luc cho tre xanh, ke ca qua dau chu ky.
      const uint8_t delay = config->time_delay_dependent_phase;
      uint16_t left = 0;
      if ((out & 7U) == 4 && remaining) left = uint16_t(remaining) + delay;
      if ((out & 7U) == 1 && led_status_delay_count < delay)
        left = delay - led_status_delay_count;
      if (left) out = (out & ~0x18U) | pedestrianBits(left);
    }
    mtfc_output_hardware(out);
    if (crossing) clearPin(OUT_OP1_GATE);
    else mtfc_output_right(out);
    debug(OUPUT_DEBUG, "\r\ndata output: [%02X]", out);
  }
  else
  {
    mtfc_output_off();
  }
}

void mtfc_output_off(void)
{
  flag_red = 0;
  led_status_delay_count = 0;
  mtfc_sys_flag.is_turn_right = false;
  mtfc_output_hardware(0);
}



void mtfc_output_hardware(uint8_t dat)
{
  static unsigned long mtfc_send_error_time = millis();
  if (dat & 0x01)
  {
    if (mtfc_card_config.is_dependent_phase == 1)
    {
      if ((led_status_delay_count) < mtfc_card_config.time_delay_dependent_phase)
      {
        debug(MAIN_DEBUG, "\r\n %s", "Dang cho delay xanh");
        debug(MAIN_DEBUG, "\r\nled_status_time_count : %d", led_status_delay_count);
        flag_red = 1;
        led_status_delay_count++;
      }
      else
      {
        debug(MAIN_DEBUG, "\r\n %s", "Chua co gi xay ra");
        debug(MAIN_DEBUG, "\r\nmillis : %d", millis());
        debug(MAIN_DEBUG, "\r\nled_status_time_count : %d", led_status_delay_count);
        flag_red = 0;
        clearPin(OUT_RED_GATE);
        setPin(OUT_GREEN_GATE);
      }
    }
    else
    {
      flag_red = 0;
      setPin(OUT_GREEN_GATE);
    }
  }
  else
  {
    // Het lenh xanh thi huy tre, ke ca nhip tat cua che do chop vang.
    flag_red = 0;
    led_status_delay_count = 0;
    clearPin(OUT_GREEN_GATE);
  }

  if (dat & 0x02)
  {
    setPin(OUT_YELLOW_GATE);
    if (millis() - mtfc_send_error_time > 1100)
    {
      mtfc_sys_flag.is_turn_right = true;
    }
    else
    {
      mtfc_sys_flag.is_turn_right = false;
      mtfc_send_error_time = millis();
    }
    flag_red = 0;
  }
  else
  {
    clearPin(OUT_YELLOW_GATE);
  }

  if (dat & 0x04)
  {
    flag_red = 0;
    setPin(OUT_RED_GATE);
    led_status_delay_count = 0;
  }
  else{
    // debug(MAIN_DEBUG, "%s\r\n", "dang chay off den do");
    clearPin(OUT_RED_GATE);
  }
  if (dat & 0x08)
    setPin(OUT_WALKING_GREEN_GATE);
  else
    clearPin(OUT_WALKING_GREEN_GATE);
  if (dat & 0x10)
    setPin(OUT_WALKING_RED_GATE);
  else
    clearPin(OUT_WALKING_RED_GATE);
  if (dat & 0x20)
    setPin(OUT_OP1_GATE);
  else
    clearPin(OUT_OP1_GATE);
  if (dat & 0x40)
    setPin(OUT_OP2_GATE);
  else
    clearPin(OUT_OP2_GATE);
  if (dat & 0x80)
    setPin(OUT_OP3_GATE);
  else
    clearPin(OUT_OP3_GATE);

  mtfc_wk.output_data = dat;
  mtfc_wk.mill_time_get_sample = millis();
  mtfc_sys_flag.is_enable_process_readSensor = true;
}

// yêu cầu mũi tên rẻ phải (thangnm)
void mtfc_output_right(uint8_t dat)
{
  if ((dat & 0x04) || ((dat & 0x02) && mtfc_sys_flag.is_turn_right))
  {
    setPin(OUT_OP1_GATE);
  }
  else
  {
    clearPin(OUT_OP1_GATE);
  }
}

uint8_t mtfc_read_sensor(void)
{
  uint8_t sen = 0;
  if (digitalRead(FB_GREEN_GATE) == 0)
  {
    bitSet(sen, GREEN_BIT);
  }

  if (digitalRead(FB_YELLOW_GATE) == 0)
  {
    bitSet(sen, YELLOW_BIT);
  }

  if (digitalRead(FB_RED_GATE) == 0)
  {
    bitSet(sen, RED_BIT);
  }

  if (digitalRead(FB_WALKING_GREEN_GATE) == 0)
  {
    bitSet(sen, WALKING_GREEN_BIT);
  }

  if (digitalRead(FB_WALKING_RED_GATE) == 0)
  {
    bitSet(sen, WALKING_RED_BIT);
  }

  return sen;
}

#pragma endregion

#pragma region STORAGE

void settings_storage(void)
{
  storageAvailable = SerialFlash.begin(FLASH_CHIP_SELECT);
  debug(MAIN_DEBUG, "%s\r\n", storageAvailable ? "OK" : "No OK");
}
#pragma endregion
