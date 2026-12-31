#include "Connect/Cli.hpp"
#include "Device/GyroDevice.hpp"
#include "Hal/Ble.hpp"
#include "Hal/Board.hpp"
#include "Hal/Wifi.hpp"
#include "Hardware.hpp"
#include "Utils/Filter.hpp"
#include "msp/msp_protocol.h"
#include "Hal/Time.hpp"
#include <algorithm>
#include <charconv>
#include <cstring>
#include <iterator>
#include <memory>
#include <optional>
#include <platform.h>

#ifdef USE_FLASHFS
#include "Hal/Flash.hpp"
#endif

namespace {

static std::optional<int> toNumber(const char* str)
{
  if (!str) return std::nullopt;

  int value = 0;
  auto [ptr, ec] = std::from_chars(str, str + std::strlen(str), value);

  if (ec == std::errc{} && *ptr == '\0')
  {
    return value;
  }

  return std::nullopt;
}

static std::optional<float> toFloat(const char* str)
{
  if (!str || *str == '\0') return std::nullopt;

  char* end = nullptr;
  errno = 0;
  float value = std::strtof(str, &end);

  if (end == str || *end != '\0' || errno == ERANGE) return std::nullopt;

  return value;
}

} // namespace

namespace Espfc::Connect {

void Cli::Param::print(Stream::Printer& stream) const
{
  if (!addr)
  {
    stream.print("UNSET");
    return;
  }
  switch (type)
  {
    case PARAM_NONE:
      stream.print("NONE");
      break;
    case PARAM_BOOL:
      stream.print(*addr != 0);
      break;
    case PARAM_BYTE:
      print(stream, *reinterpret_cast<int8_t*>(addr));
      break;
    case PARAM_BYTE_U:
      print(stream, *reinterpret_cast<uint8_t*>(addr));
      break;
    case PARAM_SHORT:
      print(stream, *reinterpret_cast<int16_t*>(addr));
      break;
    case PARAM_INT:
      print(stream, *reinterpret_cast<int32_t*>(addr));
      break;
    case PARAM_FLOAT:
      stream.print(*reinterpret_cast<float*>(addr), 4);
      break;
    case PARAM_STRING:
      stream.print(addr);
      break;
    case PARAM_BITMASK:
      stream.print((*reinterpret_cast<int32_t*>(addr) & (1ul << maxLen)) ? 1 : 0);
      break;
    case PARAM_INPUT_CHANNEL:
      print(stream, *reinterpret_cast<InputChannelConfig*>(addr));
      break;
    case PARAM_OUTPUT_CHANNEL:
      print(stream, *reinterpret_cast<OutputChannelConfig*>(addr));
      break;
    case PARAM_SCALER:
      print(stream, *reinterpret_cast<ScalerConfig*>(addr));
      break;
    case PARAM_MODE:
      print(stream, *reinterpret_cast<ActuatorCondition*>(addr));
      break;
    case PARAM_MIXER:
      print(stream, *reinterpret_cast<MixerEntry*>(addr));
      break;
    case PARAM_SERIAL:
      print(stream, *reinterpret_cast<SerialPortConfig*>(addr));
      break;
  }
}

void Cli::Param::print(Stream::Printer& stream, const OutputChannelConfig& och) const
{
  stream.print(och.servo ? 'S' : 'M');
  stream.print(' ');
  stream.print(och.reverse ? 'R' : 'N');
  stream.print(' ');
  stream.print(och.min);
  stream.print(' ');
  stream.print(och.neutral);
  stream.print(' ');
  stream.print(och.max);
}

void Cli::Param::print(Stream::Printer& stream, const InputChannelConfig& ich) const
{
  stream.print(ich.map);
  stream.print(' ');
  stream.print(ich.min);
  stream.print(' ');
  stream.print(ich.neutral);
  stream.print(' ');
  stream.print(ich.max);
  stream.print(' ');
  stream.print(ich.fsMode == 0 ? 'A' : (ich.fsMode == 1 ? 'H' : (ich.fsMode == 2 ? 'S' : '?')));
  stream.print(' ');
  stream.print(ich.fsValue);
}

void Cli::Param::print(Stream::Printer& stream, const ScalerConfig& sc) const
{
  stream.print(sc.dimension);
  stream.print(' ');
  stream.print(sc.channel);
  stream.print(' ');
  stream.print(sc.minScale);
  stream.print(' ');
  stream.print(sc.maxScale);
}

void Cli::Param::print(Stream::Printer& stream, const ActuatorCondition& ac) const
{
  stream.print(ac.id);
  stream.print(' ');
  stream.print(ac.ch);
  stream.print(' ');
  stream.print(ac.min);
  stream.print(' ');
  stream.print(ac.max);
  stream.print(' ');
  stream.print(ac.logicMode);
  stream.print(' ');
  stream.print(ac.linkId);
}

void Cli::Param::print(Stream::Printer& stream, const MixerEntry& me) const
{
  stream.print(me.src);
  stream.print(' ');
  stream.print(me.dst);
  stream.print(' ');
  stream.print(me.rate);
}

void Cli::Param::print(Stream::Printer& stream, const SerialPortConfig& sc) const
{
  stream.print(sc.functionMask);
  stream.print(' ');
  stream.print(sc.baud);
  stream.print(' ');
  stream.print(sc.blackboxBaud);
}

void Cli::Param::print(Stream::Printer& stream, int32_t v) const
{
  if (choices)
  {
    for (int32_t i = 0; choices[i]; i++)
    {
      if (i == v)
      {
        stream.print(choices[i]);
        return;
      }
    }
  }
  stream.print(v);
}

void Cli::Param::update(const char** args) const
{
  const char* v = args[2];
  if (!addr) return;
  switch (type)
  {
    case PARAM_BOOL:
      if (!v) return;
      if (*v == '0') *addr = 0;
      if (*v == '1') *addr = 1;
      break;
    case PARAM_BYTE:
      if (!v) return;
      write((int8_t)parse(v));
      break;
    case PARAM_BYTE_U:
      if (!v) return;
      write((uint8_t)parse(v));
      break;
    case PARAM_SHORT:
      if (!v) return;
      write((int16_t)parse(v));
      break;
    case PARAM_INT:
      if (!v) return;
      write((int32_t)parse(v));
      break;
    case PARAM_FLOAT:
      if (!v) return;
      write(toFloat(v).value_or(0.0f));
      break;
    case PARAM_STRING:
      write(v ? v : "");
      break;
    case PARAM_BITMASK:
      if (!v) return;
      if (*v == '0')
      {
        *reinterpret_cast<int32_t*>(addr) &= ~(1ul << maxLen);
      }
      if (*v == '1')
      {
        *reinterpret_cast<int32_t*>(addr) |= (1ul << maxLen);
      }
      break;
    case PARAM_OUTPUT_CHANNEL:
      if (!v) return;
      write(*reinterpret_cast<OutputChannelConfig*>(addr), args);
      break;
    case PARAM_INPUT_CHANNEL:
      if (!v) return;
      write(*reinterpret_cast<InputChannelConfig*>(addr), args);
      break;
    case PARAM_SCALER:
      if (!v) return;
      write(*reinterpret_cast<ScalerConfig*>(addr), args);
      break;
    case PARAM_MODE:
      if (!v) return;
      write(*reinterpret_cast<ActuatorCondition*>(addr), args);
      break;
    case PARAM_MIXER:
      if (!v) return;
      write(*reinterpret_cast<MixerEntry*>(addr), args);
      break;
    case PARAM_SERIAL:
      if (!v) return;
      write(*reinterpret_cast<SerialPortConfig*>(addr), args);
      break;
    case PARAM_NONE:
      break;
  }
}

void Cli::Param::write(OutputChannelConfig& och, const char** args) const
{
  if (args[2]) och.servo = *args[2] == 'S';
  if (args[3]) och.reverse = *args[3] == 'R';
  if (args[4]) och.min = toNumber(args[4]).value_or(och.min);
  if (args[5]) och.neutral = toNumber(args[5]).value_or(och.neutral);
  if (args[6]) och.max = toNumber(args[6]).value_or(och.max);
}

void Cli::Param::write(InputChannelConfig& ich, const char** args) const
{
  if (args[2])
  {
    const auto map = toNumber(args[2]).value_or(ich.map);
    if (map >= 0 && (size_t)map < INPUT_CHANNELS) ich.map = map;
  }
  if (args[3]) ich.min = toNumber(args[3]).value_or(ich.min);
  if (args[4]) ich.neutral = toNumber(args[4]).value_or(ich.neutral);
  if (args[5]) ich.max = toNumber(args[5]).value_or(ich.max);
  if (args[6]) ich.fsMode = *args[6] == 'A' ? 0 : (*args[6] == 'H' ? 1 : (*args[6] == 'S' ? 2 : 0));
  if (args[7]) ich.fsValue = toNumber(args[7]).value_or(ich.fsValue);
}

void Cli::Param::write(ScalerConfig& sc, const char** args) const
{
  if (args[2]) sc.dimension = (ScalerDimension)toNumber(args[2]).value_or(sc.dimension);
  if (args[3]) sc.channel = toNumber(args[3]).value_or(sc.channel);
  if (args[4]) sc.minScale = toNumber(args[4]).value_or(sc.minScale);
  if (args[5]) sc.maxScale = toNumber(args[5]).value_or(sc.maxScale);
}

void Cli::Param::write(
    ActuatorCondition& ac,
    const char** args) const
{
  const auto id =
      args[2] ? toNumber(args[2]) :
                std::optional<int>(ac.id);

  const auto channel =
      args[3] ? toNumber(args[3]) :
                std::optional<int>(ac.ch);

  const auto minimum =
      args[4] ? toNumber(args[4]) :
                std::optional<int>(ac.min);

  const auto maximum =
      args[5] ? toNumber(args[5]) :
                std::optional<int>(ac.max);

  const auto logic =
      args[6] ? toNumber(args[6]) :
                std::optional<int>(ac.logicMode);

  const auto link =
      args[7] ? toNumber(args[7]) :
                std::optional<int>(ac.linkId);

  if (!id || !channel || !minimum ||
      !maximum || !logic || !link)
  {
    return;
  }

  if (*id < 0 || *id >= MODE_COUNT ||
      *channel < AXIS_AUX_1 ||
      *channel >= static_cast<int>(INPUT_CHANNELS) ||
      *minimum < 900 ||
      *maximum > 2100 ||
      *minimum > *maximum ||
      *logic < 0 || *logic > 255 ||
      *link < 0 || *link > 255)
  {
    return;
  }

  ActuatorCondition candidate{};

  candidate.id = static_cast<uint8_t>(*id);
  candidate.ch = static_cast<uint8_t>(*channel);

  candidate.min = static_cast<int16_t>(*minimum);
  candidate.max = static_cast<int16_t>(*maximum);

  candidate.logicMode =
      static_cast<uint8_t>(*logic);

  candidate.linkId =
      static_cast<uint8_t>(*link);

  if (candidate.id == MODE_POSITION_HOLD &&
      candidate.min < candidate.max &&
      !validPositionCondition(candidate))
  {
    return;
  }

  ac = candidate;
}

void Cli::Param::write(MixerEntry& ac, const char** args) const
{
  if (args[2]) ac.src = std::clamp<int>(toNumber(args[2]).value_or(ac.src), 0, MIXER_SOURCE_MAX - 1);
  if (args[3]) ac.dst = std::clamp<int>(toNumber(args[3]).value_or(ac.dst), 0, (int)(OUTPUT_CHANNELS - 1));
  if (args[4]) ac.rate = std::clamp<int>(toNumber(args[4]).value_or(ac.rate), -1000, 1000);
}

void Cli::Param::write(SerialPortConfig& sc, const char** args) const
{
  if (args[2]) sc.functionMask = toNumber(args[2]).value_or(sc.functionMask);
  if (args[3]) sc.baud = toNumber(args[3]).value_or(sc.baud);
  if (args[4]) sc.blackboxBaud = toNumber(args[4]).value_or(sc.blackboxBaud);
}

void Cli::Param::write(const char* v) const
{
  *addr = 0;
  std::strncat(addr, v, maxLen);
}

int32_t Cli::Param::parse(const char* v) const
{
  if (choices)
  {
    for (size_t i = 0; choices[i]; i++)
    {
      if (strcasecmp(v, choices[i]) == 0) return i;
    }
  }
  return toNumber(v).value_or(0);
}

Cli::Cli(Model& model): _model(model), _active(false), _interactive(false)
{
  _params = initialize(_model.config);
}

const Cli::Param* Cli::initialize(ModelConfig& c)
{
  const char** busDevChoices = Hal::BusDevice::getNames();
  const char** gyroDevChoices = Device::GyroDevice::getNames();
  const char** baroDevChoices = Device::BaroDevice::getNames();
  const char** magDevChoices = Device::MagDevice::getNames();

  const char** fusionModeChoices = FusionConfig::getModeNames();
  static const char* const* protocolChoices = Hal::EscDriver::getProtocolNames();

  // clang-format off
  static const char* gyroDlpfChoices[]   = { "256Hz", "188Hz", "98Hz", "42Hz", "20Hz", "10Hz", "5Hz", "EXPERIMENTAL", nullptr };
  static const char* debugModeChoices[]  = {  "NONE", "CYCLETIME", "BATTERY", "GYRO_FILTERED", "ACCELEROMETER", "PIDLOOP", "RC_INTERPOLATION",
                                              "ANGLERATE", "ESC_SENSOR", "SCHEDULER", "STACK", "ESC_SENSOR_RPM", "ESC_SENSOR_TMP", "ALTITUDE", "FFT",
                                              "FFT_TIME", "FFT_FREQ", "RX_FRSKY_SPI", "RX_SFHSS_SPI", "GYRO_RAW", "MULTI_GYRO_RAW", "MULTI_GYRO_DIFF",
                                              "MAX7456_SIGNAL", "MAX7456_SPICLOCK", "SBUS", "FPORT", "RANGEFINDER", "RANGEFINDER_QUALITY", "OPTICALFLOW", "LIDAR_TF",
                                              "ADC_INTERNAL", "RUNAWAY_TAKEOFF", "SDIO", "CURRENT_SENSOR", "USB", "SMARTAUDIO", "RTH", "ITERM_RELAX",
                                              "ACRO_TRAINER", "RC_SMOOTHING", "RX_SIGNAL_LOSS", "RC_SMOOTHING_RATE", "ANTI_GRAVITY", "DYN_LPF", "RX_SPEKTRUM_SPI",
                                              "DSHOT_RPM_TELEMETRY", "RPM_FILTER", "D_MAX", "AC_CORRECTION", "AC_ERROR", "MULTI_GYRO_SCALED", "DSHOT_RPM_ERRORS",
                                              "CRSF_LINK_STATISTICS_UPLINK", "CRSF_LINK_STATISTICS_PWR", "CRSF_LINK_STATISTICS_DOWN", "BARO", "AUTOPILOT_ALTITUDE",
                                              "DYN_IDLE", "FEEDFORWARD_LIMIT", "FEEDFORWARD", "BLACKBOX_OUTPUT", "GYRO_SAMPLE", "RX_TIMING", "D_LPF",
                                              "VTX_TRAMP", "GHST", "GHST_MSP", "SCHEDULER_DETERMINISM", "TIMING_ACCURACY", "RX_EXPRESSLRS_SPI",
                                              "RX_EXPRESSLRS_PHASELOCK", "RX_STATE_TIME", "GPS_RESCUE_VELOCITY", "GPS_RESCUE_HEADING", "GPS_RESCUE_TRACKING",
                                              "GPS_CONNECTION", "ATTITUDE", "VTX_MSP", "GPS_DOP", "FAILSAFE", "GYRO_CALIBRATION", "ANGLE_MODE", "ANGLE_TARGET",
                                              "CURRENT_ANGLE", "DSHOT_TELEMETRY_COUNTS", "RPM_LIMIT", "RC_STATS", "MAG_CALIB", "MAG_TASK_RATE", "EZLANDING", "TPA",
                                              "S_TERM", "SPA", "TASK", "GIMBAL", "WING_SETPOINT", "CHIRP", "FLASH_TEST_PRBS", "MAVLINK_TELEMETRY",
                                              "AUTOPILOT_PID", "POSITION_NAV", "AUTOPILOT_STOP", "PITOT", nullptr };
  static const char* filterTypeChoices[] = { "PT1", "BIQUAD", "PT2", "PT3", "NOTCH", "NOTCH_DF1", "BPF", "FO", "FIR2", "MEDIAN3", "NONE", nullptr };
  static const char* alignChoices[]      = { "DEFAULT", "CW0", "CW90", "CW180", "CW270", "CW0_FLIP", "CW90_FLIP", "CW180_FLIP", "CW270_FLIP", "CUSTOM", nullptr };
  static const char* mixerTypeChoices[]  = { "NONE", "TRI", "QUADP", "QUADX", "BI",
                                              "GIMBAL", "Y6", "HEX6", "FWING", "Y4",
                                              "HEX6X", "OCTOX8", "OCTOFLATP", "OCTOFLATX", "AIRPLANE",
                                              "HELI120", "HELI90", "VTAIL4", "HEX6H", "PPMSERVO",
                                              "DUALCOPTER", "SINGLECOPTER", "ATAIL4", "CUSTOM", "CUSTOMAIRPLANE",
                                              "CUSTOMTRI", "QUADX1234", nullptr };
  static const char* inputRateTypeChoices[] = { "BETAFLIGHT", "RACEFLIGHT", "KISS", "ACTUAL", "QUICK", nullptr };
  static const char* throtleLimitTypeChoices[] = { "NONE", "SCALE", "CLIP", nullptr };
  static const char* inputItermRelaxChoices[] = { "OFF", "RP", "RPY", "RP_INC", "RPY_INC", nullptr };

  static const char* voltageSourceChoices[] = { "NONE", "ADC", nullptr };
  static const char* currentSourceChoices[] = { "NONE", "ADC", nullptr };
  static const char* blackboxDevChoices[] = { "NONE", "FLASH", "SD_CARD", "SERIAL", nullptr };
  static const char* blackboxModeChoices[] = { "NORMAL", "TEST", "ALWAYS", nullptr };
  static const char* ledTypeChoices[] = { "SIMPLE", "STRIP", nullptr };
  static const char* simplifiedTunigModeChoices[] = { "OFF", "RP", "RPY", nullptr };
  static const char* vtxSmartAudioVersionChoices[] = { "V1", "V2", "V21", nullptr };
  static const char* tpaModeChoices[] = { "PD", "D", nullptr };

  size_t i = 0;
  static Param params[] = {

      Param("feature_gps", &c.featureMask, 7),
      Param("feature_motor_stop", &c.featureMask, 4),
      Param("feature_rx_ppm", &c.featureMask, 0),
      Param("feature_rx_serial", &c.featureMask, 3),
      Param("feature_rx_spi", &c.featureMask, 25),
      Param("feature_soft_serial", &c.featureMask, 6),
      Param("feature_telemetry", &c.featureMask, 10),

      Param("debug_mode", &c.debug.mode, debugModeChoices),
      Param("debug_axis", &c.debug.axis),

      Param("gyro_bus", &c.gyro.bus, busDevChoices),
      Param("gyro_dev", &c.gyro.dev, gyroDevChoices),
      Param("gyro_dlpf", &c.gyro.dlpf, gyroDlpfChoices),
      Param("gyro_align", &c.gyro.align, alignChoices),
      Param("gyro_lpf_type", &c.gyro.filter.type, filterTypeChoices),
      Param("gyro_lpf_freq", &c.gyro.filter.freq),
      Param("gyro_lpf2_type", &c.gyro.filter2.type, filterTypeChoices),
      Param("gyro_lpf2_freq", &c.gyro.filter2.freq),
      Param("gyro_lpf3_type", &c.gyro.filter3.type, filterTypeChoices),
      Param("gyro_lpf3_freq", &c.gyro.filter3.freq),
      Param("gyro_notch1_freq", &c.gyro.notch1Filter.freq),
      Param("gyro_notch1_cutoff", &c.gyro.notch1Filter.cutoff),
      Param("gyro_notch2_freq", &c.gyro.notch2Filter.freq),
      Param("gyro_notch2_cutoff", &c.gyro.notch2Filter.cutoff),
      Param("gyro_dyn_lpf_min", &c.gyro.dynLpfFilter.cutoff),
      Param("gyro_dyn_lpf_max", &c.gyro.dynLpfFilter.freq),
      Param("gyro_dyn_notch_count", &c.gyro.dynamicFilter.count),
      Param("gyro_dyn_notch_q", &c.gyro.dynamicFilter.q),
      Param("gyro_dyn_notch_min", &c.gyro.dynamicFilter.min_freq),
      Param("gyro_dyn_notch_max", &c.gyro.dynamicFilter.max_freq),
      Param("gyro_rpm_harmonics", &c.gyro.rpmFilter.harmonics),
      Param("gyro_rpm_q", &c.gyro.rpmFilter.q),
      Param("gyro_rpm_min_freq", &c.gyro.rpmFilter.minFreq),
      Param("gyro_rpm_fade", &c.gyro.rpmFilter.fade),
      Param("gyro_rpm_weight_1", &c.gyro.rpmFilter.weights[0]),
      Param("gyro_rpm_weight_2", &c.gyro.rpmFilter.weights[1]),
      Param("gyro_rpm_weight_3", &c.gyro.rpmFilter.weights[2]),
      Param("gyro_rpm_tlm_lpf_freq", &c.gyro.rpmFilter.freqLpf),
      Param("gyro_offset_x", &c.gyro.bias[0]),
      Param("gyro_offset_y", &c.gyro.bias[1]),
      Param("gyro_offset_z", &c.gyro.bias[2]),

      Param("gyro_tuning", &c.simplifiedTuning.gyroFilter),
      Param("gyro_tuning_gain", &c.simplifiedTuning.gyroFilterMultiplier),

      Param("accel_bus", &c.accel.bus, busDevChoices),
      Param("accel_dev", &c.accel.dev, gyroDevChoices),
      Param("accel_lpf_type", &c.accel.filter.type, filterTypeChoices),
      Param("accel_lpf_freq", &c.accel.filter.freq),
      Param("accel_offset_x", &c.accel.bias[0]),
      Param("accel_offset_y", &c.accel.bias[1]),
      Param("accel_offset_z", &c.accel.bias[2]),
      Param("accel_trim_roll", &c.accel.trim[1]),
      Param("accel_trim_pitch", &c.accel.trim[0]),

      Param("mag_bus", &c.mag.bus, busDevChoices),
      Param("mag_dev", &c.mag.dev, magDevChoices),
      Param("mag_align", &c.mag.align, alignChoices),
      Param("mag_declination", &c.mag.declination),
      Param("mag_filter_type", &c.mag.filter.type, filterTypeChoices),
      Param("mag_filter_lpf", &c.mag.filter.freq),
      Param("mag_offset_x", &c.mag.offset[0]),
      Param("mag_offset_y", &c.mag.offset[1]),
      Param("mag_offset_z", &c.mag.offset[2]),
      Param("mag_scale_x", &c.mag.scale[0]),
      Param("mag_scale_y", &c.mag.scale[1]),
      Param("mag_scale_z", &c.mag.scale[2]),

      Param("baro_bus", &c.baro.bus, busDevChoices),
      Param("baro_dev", &c.baro.dev, baroDevChoices),
      Param("baro_lpf_type", &c.baro.filter.type, filterTypeChoices),
      Param("baro_lpf_freq", &c.baro.filter.freq),

      Param("gps_min_sats", &c.gps.minSats),
      Param("gps_set_home_once", &c.gps.setHomeOnce),

      Param("gps_gnss_mode", &c.gps.gnssMode),
      Param("gps_enable_dual_band", &c.gps.enableDualBand),
      Param("gps_enable_gps", &c.gps.enableGPS),
      Param("gps_enable_glonass", &c.gps.enableGLONASS),
      Param("gps_enable_galileo", &c.gps.enableGalileo),
      Param("gps_enable_beidou", &c.gps.enableBeiDou),
      Param("gps_enable_qzss", &c.gps.enableQZSS),
      Param("gps_enable_sbas", &c.gps.enableSBAS),

      Param("board_align_roll", &c.boardAlignment[0]),
      Param("board_align_pitch", &c.boardAlignment[1]),
      Param("board_align_yaw", &c.boardAlignment[2]),

      Param("vbat_source", &c.vbat.source, voltageSourceChoices),
      Param("vbat_scale", &c.vbat.scale),
      Param("vbat_mul", &c.vbat.resMult),
      Param("vbat_div", &c.vbat.resDiv),
      Param("vbat_cell_warn", &c.vbat.cellWarning),

      Param("ibat_source", &c.ibat.source, currentSourceChoices),
      Param("ibat_scale", &c.ibat.scale),
      Param("ibat_offset", &c.ibat.offset),

      Param("fusion_mode", &c.fusion.mode, fusionModeChoices),
      Param("fusion_gain_p", &c.fusion.gain),
      Param("fusion_gain_i", &c.fusion.gainI),
      Param("fusion_use_mag", &c.fusion.useMag),

      Param("input_rate_type", &c.input.rateType, inputRateTypeChoices),

      Param("input_roll_rate", &c.input.rate[0]),
      Param("input_roll_srate", &c.input.superRate[0]),
      Param("input_roll_expo", &c.input.expo[0]),
      Param("input_roll_limit", &c.input.rateLimit[0]),

      Param("input_pitch_rate", &c.input.rate[1]),
      Param("input_pitch_srate", &c.input.superRate[1]),
      Param("input_pitch_expo", &c.input.expo[1]),
      Param("input_pitch_limit", &c.input.rateLimit[1]),

      Param("input_yaw_rate", &c.input.rate[2]),
      Param("input_yaw_srate", &c.input.superRate[2]),
      Param("input_yaw_expo", &c.input.expo[2]),
      Param("input_yaw_limit", &c.input.rateLimit[2]),

      Param("input_deadband", &c.input.deadband),
      Param("input_airmode_threshold", &c.input.airModeActivateThreshold),

      Param("input_min", &c.input.minRc),
      Param("input_mid", &c.input.midRc),
      Param("input_max", &c.input.maxRc),

      Param("input_filter", &c.input.filterEnable),
      Param("input_lpf_type", &c.input.filter.type, filterTypeChoices),
      Param("input_lpf_freq", &c.input.filter.freq),
      Param("input_lpf_factor", &c.input.filterAutoFactor),
      Param("input_lpf_throttle_type", &c.input.filterThrottle.type, filterTypeChoices),
      Param("input_lpf_throttle_freq", &c.input.filterThrottle.freq),
      Param("input_lpf_throttle_factor", &c.input.filterAutoThrottleFactor),
      Param("input_ff_lpf_type", &c.input.filterDerivative.type, filterTypeChoices),
      Param("input_ff_lpf_freq", &c.input.filterDerivative.freq),

      Param("input_rssi_channel", &c.input.rssiChannel),

      Param("input_0", &c.input.channel[0]),
      Param("input_1", &c.input.channel[1]),
      Param("input_2", &c.input.channel[2]),
      Param("input_3", &c.input.channel[3]),
      Param("input_4", &c.input.channel[4]),
      Param("input_5", &c.input.channel[5]),
      Param("input_6", &c.input.channel[6]),
      Param("input_7", &c.input.channel[7]),
      Param("input_8", &c.input.channel[8]),
      Param("input_9", &c.input.channel[9]),
      Param("input_10", &c.input.channel[10]),
      Param("input_11", &c.input.channel[11]),
      Param("input_12", &c.input.channel[12]),
      Param("input_13", &c.input.channel[13]),
      Param("input_14", &c.input.channel[14]),
      Param("input_15", &c.input.channel[15]),

      Param("failsafe_delay", &c.failsafe.delay),
      Param("failsafe_kill_switch", &c.failsafe.killSwitch),

      Param("arming_small_angle", &c.arming.smallAngle),

      Param("vtx_power", &c.vtx.power),
      Param("vtx_channel", &c.vtx.channel),
      Param("vtx_band", &c.vtx.band),
      Param("vtx_low_power_disarm", &c.vtx.lowPowerDisarm),
      Param("vtx_pit_mode", &c.vtx.pitMode),
      Param("vtx_freq", &c.vtx.frequency),
      Param("vtx_pit_mode_freq", &c.vtx.pitModeFrequency),
      Param("vtx_smartaudio_version", &c.vtx.smartAudioVersion, vtxSmartAudioVersionChoices),

#ifdef ESPFC_SERIAL_0
      Param("serial_0", &c.serial[SERIAL_UART_0]),
#endif
#ifdef ESPFC_SERIAL_1
      Param("serial_1", &c.serial[SERIAL_UART_1]),
#endif
#ifdef ESPFC_SERIAL_2
      Param("serial_2", &c.serial[SERIAL_UART_2]),
#endif
#ifdef ESPFC_SERIAL_SOFT_0
      Param("serial_soft_0", &c.serial[SERIAL_SOFT_0]),
#endif
#ifdef ESPFC_SERIAL_SOFT_1
      Param("serial_soft_1", &c.serial[SERIAL_SOFT_1]),
#endif
#ifdef ESPFC_SERIAL_USB
      Param("serial_usb", &c.serial[SERIAL_USB]),
#endif

      Param("scaler_0", &c.scaler[0]),
      Param("scaler_1", &c.scaler[1]),
      Param("scaler_2", &c.scaler[2]),

      Param("mode_0", &c.conditions[0]),
      Param("mode_1", &c.conditions[1]),
      Param("mode_2", &c.conditions[2]),
      Param("mode_3", &c.conditions[3]),
      Param("mode_4", &c.conditions[4]),
      Param("mode_5", &c.conditions[5]),
      Param("mode_6", &c.conditions[6]),
      Param("mode_7", &c.conditions[7]),

      Param("pid_sync", &c.loopSync),
      Param("pid_tuning", &c.simplifiedTuning.pidsMode, simplifiedTunigModeChoices),
      Param("pid_tuning_gain", &c.simplifiedTuning.masterMultiplier),
      Param("pid_tuning_rp_ratio", &c.simplifiedTuning.rollPitchRatio),
      Param("pid_tuning_i_gain", &c.simplifiedTuning.iGain),
      Param("pid_tuning_d_gain", &c.simplifiedTuning.dGain),
      Param("pid_tuning_pi_gain", &c.simplifiedTuning.piGain),
      // Param("pid_tuning_d_max_gain", &c.simplifiedTuning.dMaxGain),
      Param("pid_tuning_ff_gain", &c.simplifiedTuning.ffGain),
      Param("pid_tuning_pitch_pi_gain", &c.simplifiedTuning.pitchPiGain),

      Param("pid_roll_p", &c.pid[FC_PID_ROLL].P),
      Param("pid_roll_i", &c.pid[FC_PID_ROLL].I),
      Param("pid_roll_d", &c.pid[FC_PID_ROLL].D),
      Param("pid_roll_f", &c.pid[FC_PID_ROLL].F),

      Param("pid_pitch_p", &c.pid[FC_PID_PITCH].P),
      Param("pid_pitch_i", &c.pid[FC_PID_PITCH].I),
      Param("pid_pitch_d", &c.pid[FC_PID_PITCH].D),
      Param("pid_pitch_f", &c.pid[FC_PID_PITCH].F),

      Param("pid_yaw_p", &c.pid[FC_PID_YAW].P),
      Param("pid_yaw_i", &c.pid[FC_PID_YAW].I),
      Param("pid_yaw_d", &c.pid[FC_PID_YAW].D),
      Param("pid_yaw_f", &c.pid[FC_PID_YAW].F),

      Param("pid_level_p", &c.pid[FC_PID_LEVEL].P),
      Param("pid_level_i", &c.pid[FC_PID_LEVEL].I),
      Param("pid_level_d", &c.pid[FC_PID_LEVEL].D),
      Param("pid_level_f", &c.pid[FC_PID_LEVEL].F),

      Param("pid_level_angle_limit", &c.level.angleLimit),
      Param("pid_level_rate_limit", &c.level.rateLimit),
      Param("pid_level_lpf_type", &c.level.ptermFilter.type, filterTypeChoices),
      Param("pid_level_lpf_freq", &c.level.ptermFilter.freq),

      Param("pid_althold_pos_p", &c.pid[FC_PID_ALT].P),
      Param("pid_althold_vel_p", &c.pid[FC_PID_VEL].P),
      Param("pid_althold_vel_i", &c.pid[FC_PID_VEL].I),
      Param("pid_althold_vel_d", &c.pid[FC_PID_VEL].D),
      Param("pid_althold_vel_f", &c.pid[FC_PID_VEL].F),
      Param("pid_althold_iterm_center", &c.altHold.itermCenter),
      Param("pid_althold_iterm_range", &c.altHold.itermRange),
      Param("pid_althold_baro_tau", &c.altHold.baroTau),

      Param("pid_yaw_lpf_type", &c.yaw.filter.type, filterTypeChoices),
      Param("pid_yaw_lpf_freq", &c.yaw.filter.freq),

      Param("pid_dterm_lpf_type", &c.dterm.filter.type, filterTypeChoices),
      Param("pid_dterm_lpf_freq", &c.dterm.filter.freq),
      Param("pid_dterm_lpf2_type", &c.dterm.filter2.type, filterTypeChoices),
      Param("pid_dterm_lpf2_freq", &c.dterm.filter2.freq),
      Param("pid_dterm_notch_freq", &c.dterm.notchFilter.freq),
      Param("pid_dterm_notch_cutoff", &c.dterm.notchFilter.cutoff),
      Param("pid_dterm_dyn_lpf_min", &c.dterm.dynLpfFilter.cutoff),
      Param("pid_dterm_dyn_lpf_max", &c.dterm.dynLpfFilter.freq),
      Param("pid_dterm_tuning", &c.simplifiedTuning.dtermFilter),
      Param("pid_dterm_tuning_gain", &c.simplifiedTuning.dtermFilterMultiplier),

      Param("pid_iterm_limit", &c.iterm.limit),
      Param("pid_iterm_zero", &c.iterm.lowThrottleZeroIterm),
      Param("pid_iterm_relax", &c.iterm.relax, inputItermRelaxChoices),
      Param("pid_iterm_relax_cutoff", &c.iterm.relaxCutoff),

      Param("pid_tpa_mode", &c.controller.tpaMode, tpaModeChoices),
      Param("pid_tpa_scale", &c.controller.tpaScale),
      Param("pid_tpa_breakpoint", &c.controller.tpaBreakpoint),

      Param("mixer_sync", &c.mixerSync),
      Param("mixer_type", &c.mixer.type, mixerTypeChoices),
      Param("mixer_yaw_reverse", &c.mixer.yawReverse),
      Param("mixer_throttle_limit_type", &c.output.throttleLimitType, throtleLimitTypeChoices),
      Param("mixer_throttle_limit_percent", &c.output.throttleLimitPercent),
      Param("mixer_output_limit", &c.output.motorLimit),

      Param("output_motor_protocol", &c.output.protocol, protocolChoices),
      Param("output_motor_async", &c.output.async),
      Param("output_motor_rate", &c.output.rate),
      Param("output_motor_idle", &c.output.motorIdle),
#ifdef ESPFC_DSHOT_TELEMETRY
      Param("output_motor_poles", &c.output.motorPoles),
      Param("output_dshot_telemetry", &c.output.dshotTelemetry),
#endif
      Param("output_servo_rate", &c.output.servoRate),

      Param("output_min_command", &c.output.minCommand),
      Param("output_max_throttle", &c.output.maxThrottle),
      Param("output_0", &c.output.channel[0]),
      Param("output_1", &c.output.channel[1]),
      Param("output_2", &c.output.channel[2]),
      Param("output_3", &c.output.channel[3]),
#if ESPFC_OUTPUT_COUNT > 4
      Param("output_4", &c.output.channel[4]),
#endif
#if ESPFC_OUTPUT_COUNT > 5
      Param("output_5", &c.output.channel[5]),
#endif
#if ESPFC_OUTPUT_COUNT > 6
      Param("output_6", &c.output.channel[6]),
#endif
#if ESPFC_OUTPUT_COUNT > 7
      Param("output_7", &c.output.channel[7]),
#endif
#ifdef ESPFC_INPUT
      Param("pin_input_rx", &c.pin[PIN_INPUT_RX]),
      Param("pin_input_rx_invert", &c.input.ppmInvert),
#endif
      Param("pin_output_0", &c.pin[PIN_OUTPUT_0]),
      Param("pin_output_1", &c.pin[PIN_OUTPUT_1]),
      Param("pin_output_2", &c.pin[PIN_OUTPUT_2]),
      Param("pin_output_3", &c.pin[PIN_OUTPUT_3]),
#if ESPFC_OUTPUT_COUNT > 4
      Param("pin_output_4", &c.pin[PIN_OUTPUT_4]),
#endif
#if ESPFC_OUTPUT_COUNT > 5
      Param("pin_output_5", &c.pin[PIN_OUTPUT_5]),
#endif
#if ESPFC_OUTPUT_COUNT > 6
      Param("pin_output_6", &c.pin[PIN_OUTPUT_6]),
#endif
#if ESPFC_OUTPUT_COUNT > 7
      Param("pin_output_7", &c.pin[PIN_OUTPUT_7]),
#endif
      Param("pin_button", &c.pin[PIN_BUTTON]),
      Param("pin_buzzer", &c.pin[PIN_BUZZER]),
      Param("pin_led", &c.pin[PIN_LED_BLINK]),
#if defined(ESPFC_SERIAL_0) && defined(ESPFC_SERIAL_REMAP_PINS)
      Param("pin_serial_0_tx", &c.pin[PIN_SERIAL_0_TX]),
      Param("pin_serial_0_rx", &c.pin[PIN_SERIAL_0_RX]),
#endif
#if defined(ESPFC_SERIAL_1) && defined(ESPFC_SERIAL_REMAP_PINS)
      Param("pin_serial_1_tx", &c.pin[PIN_SERIAL_1_TX]),
      Param("pin_serial_1_rx", &c.pin[PIN_SERIAL_1_RX]),
#endif
#if defined(ESPFC_SERIAL_2) && defined(ESPFC_SERIAL_REMAP_PINS)
      Param("pin_serial_2_tx", &c.pin[PIN_SERIAL_2_TX]),
      Param("pin_serial_2_rx", &c.pin[PIN_SERIAL_2_RX]),
#endif
#ifdef ESPFC_I2C_0
      Param("pin_i2c_scl", &c.pin[PIN_I2C_0_SCL]),
      Param("pin_i2c_sda", &c.pin[PIN_I2C_0_SDA]),
#endif
#ifdef ESPFC_ADC_VBAT
      Param("pin_input_adc_vbat", &c.pin[PIN_INPUT_ADC_VBAT]),
#endif
#ifdef ESPFC_ADC_IBAT
      Param("pin_input_adc_ibat", &c.pin[PIN_INPUT_ADC_IBAT]),
#endif
#ifdef ESPFC_SPI_0
      Param("pin_spi_0_sck", &c.pin[PIN_SPI_0_SCK]),
      Param("pin_spi_0_mosi", &c.pin[PIN_SPI_0_MOSI]),
      Param("pin_spi_0_miso", &c.pin[PIN_SPI_0_MISO]),
      Param("pin_spi_cs_0", &c.pin[PIN_SPI_CS0]),
      Param("pin_spi_cs_1", &c.pin[PIN_SPI_CS1]),
      Param("pin_spi_cs_2", &c.pin[PIN_SPI_CS2]),
#endif
      Param("pin_buzzer_invert", &c.buzzer.inverted),
      Param("pin_led_invert", &c.led.invert),
      Param("pin_led_type", &c.led.type, ledTypeChoices),

#ifdef ESPFC_I2C_0
      Param("i2c_speed", &c.i2cSpeed),
#endif
      Param("rescue_config_delay", &c.rescueConfigDelay),

      // Param("telemetry", &c.telemetry),
      Param("telemetry_interval", &c.telemetryInterval),

      Param("blackbox_dev", &c.blackbox.dev, blackboxDevChoices),
      Param("blackbox_mode", &c.blackbox.mode, blackboxModeChoices),
      Param("blackbox_rate", &c.blackbox.pDenom),
      Param("blackbox_log_acc", &c.blackbox.fieldsMask, BLACKBOX_FIELD_ACC),
      Param("blackbox_log_alt", &c.blackbox.fieldsMask, BLACKBOX_FIELD_ALTITUDE),
      Param("blackbox_log_atti", &c.blackbox.fieldsMask, BLACKBOX_FIELD_ATTITUDE),
      Param("blackbox_log_bat", &c.blackbox.fieldsMask, BLACKBOX_FIELD_BATTERY),
      Param("blackbox_log_debug", &c.blackbox.fieldsMask, BLACKBOX_FIELD_DEBUG_LOG),
      Param("blackbox_log_gps", &c.blackbox.fieldsMask, BLACKBOX_FIELD_GPS),
      Param("blackbox_log_gyro", &c.blackbox.fieldsMask, BLACKBOX_FIELD_GYRO),
      Param("blackbox_log_gyro_raw", &c.blackbox.fieldsMask, BLACKBOX_FIELD_GYROUNFILT),
      Param("blackbox_log_mag", &c.blackbox.fieldsMask, BLACKBOX_FIELD_MAG),
      Param("blackbox_log_motor", &c.blackbox.fieldsMask, BLACKBOX_FIELD_MOTOR),
      Param("blackbox_log_pid", &c.blackbox.fieldsMask, BLACKBOX_FIELD_PID),
      Param("blackbox_log_pitot", &c.blackbox.fieldsMask, BLACKBOX_FIELD_PITOT),
      Param("blackbox_log_rc", &c.blackbox.fieldsMask, BLACKBOX_FIELD_RC_COMMANDS),
      Param("blackbox_log_rpm", &c.blackbox.fieldsMask, BLACKBOX_FIELD_RPM),
      Param("blackbox_log_rssi", &c.blackbox.fieldsMask, BLACKBOX_FIELD_RSSI),
      Param("blackbox_log_servo", &c.blackbox.fieldsMask, BLACKBOX_FIELD_SERVO),
      Param("blackbox_log_sp", &c.blackbox.fieldsMask, BLACKBOX_FIELD_SETPOINT),

      Param("model_name", PARAM_STRING, &c.modelName[0], nullptr, MODEL_NAME_LEN),

#ifdef ESPFC_SERIAL_SOFT_0_WIFI
      Param("wifi_ssid", PARAM_STRING, &c.wireless.ssid[0], nullptr, WirelessConfig::MAX_LEN),
      Param("wifi_pass", PARAM_STRING, &c.wireless.pass[0], nullptr, WirelessConfig::MAX_LEN),
      Param("wifi_tcp_port", &c.wireless.port),
#endif

      Param("mix_outputs", &c.customMixerCount),
      Param("mix_0", &c.customMixes[i++]),
      Param("mix_1", &c.customMixes[i++]),
      Param("mix_2", &c.customMixes[i++]),
      Param("mix_3", &c.customMixes[i++]),
      Param("mix_4", &c.customMixes[i++]),
      Param("mix_5", &c.customMixes[i++]),
      Param("mix_6", &c.customMixes[i++]),
      Param("mix_7", &c.customMixes[i++]),
      Param("mix_8", &c.customMixes[i++]),
      Param("mix_9", &c.customMixes[i++]),
      Param("mix_10", &c.customMixes[i++]),
      Param("mix_11", &c.customMixes[i++]),
      Param("mix_12", &c.customMixes[i++]),
      Param("mix_13", &c.customMixes[i++]),
      Param("mix_14", &c.customMixes[i++]),
      Param("mix_15", &c.customMixes[i++]),
      Param("mix_16", &c.customMixes[i++]),
      Param("mix_17", &c.customMixes[i++]),
      Param("mix_18", &c.customMixes[i++]),
      Param("mix_19", &c.customMixes[i++]),
      Param("mix_20", &c.customMixes[i++]),
      Param("mix_21", &c.customMixes[i++]),
      Param("mix_22", &c.customMixes[i++]),
      Param("mix_23", &c.customMixes[i++]),
      Param("mix_24", &c.customMixes[i++]),
      Param("mix_25", &c.customMixes[i++]),
      Param("mix_26", &c.customMixes[i++]),
      Param("mix_27", &c.customMixes[i++]),
      Param("mix_28", &c.customMixes[i++]),
      Param("mix_29", &c.customMixes[i++]),
      Param("mix_30", &c.customMixes[i++]),
      Param("mix_31", &c.customMixes[i++]),
      Param("mix_32", &c.customMixes[i++]),
      Param("mix_33", &c.customMixes[i++]),
      Param("mix_34", &c.customMixes[i++]),
      Param("mix_35", &c.customMixes[i++]),
      Param("mix_36", &c.customMixes[i++]),
      Param("mix_37", &c.customMixes[i++]),
      Param("mix_38", &c.customMixes[i++]),
      Param("mix_39", &c.customMixes[i++]),
      Param("mix_40", &c.customMixes[i++]),
      Param("mix_41", &c.customMixes[i++]),
      Param("mix_42", &c.customMixes[i++]),
      Param("mix_43", &c.customMixes[i++]),
      Param("mix_44", &c.customMixes[i++]),
      Param("mix_45", &c.customMixes[i++]),
      Param("mix_46", &c.customMixes[i++]),
      Param("mix_47", &c.customMixes[i++]),
      Param("mix_48", &c.customMixes[i++]),
      Param("mix_49", &c.customMixes[i++]),
      Param("mix_50", &c.customMixes[i++]),
      Param("mix_51", &c.customMixes[i++]),
      Param("mix_52", &c.customMixes[i++]),
      Param("mix_53", &c.customMixes[i++]),
      Param("mix_54", &c.customMixes[i++]),
      Param("mix_55", &c.customMixes[i++]),
      Param("mix_56", &c.customMixes[i++]),
      Param("mix_57", &c.customMixes[i++]),
      Param("mix_58", &c.customMixes[i++]),
      Param("mix_59", &c.customMixes[i++]),
      Param("mix_60", &c.customMixes[i++]),
      Param("mix_61", &c.customMixes[i++]),
      Param("mix_62", &c.customMixes[i++]),
      Param("mix_63", &c.customMixes[i++]),

      Param() // terminate
  };
  // clang-format on

  static const bool converted = [&c]() {
    const auto base = reinterpret_cast<uintptr_t>(&c);
    for (auto& param : params)
    {
      if (!param.name) break;
      param.offset = reinterpret_cast<uintptr_t>(param.addr) - base;
    }
    return true;
  }();
  (void)converted;
  return params;
}

Cli::Param Cli::boundParam(size_t index) const
{
  auto param = _params[index];
  param.addr = reinterpret_cast<char*>(&_model.config) + param.offset;
  return param;
}

bool Cli::process(const char c, CliCmd& cmd, Stream::Printer& stream)
{
  // configurator handshake
  if (!_active && c == '#')
  {
    // FIXME: detect disconnection
    _active = true;
    _interactive = true;
    stream.println();
    stream.println("Entering CLI Mode, type 'exit' to return, or 'help'");
    stream.println();
    _model.setArmingDisabled(ARMING_DISABLED_CLI, true);
    cmd = {};
    return true;
  }

  // non-interactive session enter byte 0x02
  if (c == 0x02)
  {
    _active = true;
    stream.write(0x02);
    cmd = {};
    return true;
  }
  // non-interactive session exit byte 0x03
  if (c == 0x03)
  {
    _active = false;
    stream.write(0x03);
    cmd = {};
    return true;
  }

  // CTRL-D
  if (c == 0x04)
  {
    stream.println();
    stream.println("# leaving CLI mode, unsaved changes lost");
    _active = false;
    _interactive = false;
    _model.setArmingDisabled(ARMING_DISABLED_CLI, false);
    cmd = {};
    return true;
  }

  // handle backspace
  if (c == '\b')
  {
    if (cmd.index) cmd.buff[--cmd.index] = '\0';
    return false;
  }

  // execute on end line
  bool endl = c == '\n' || c == '\r';
  if (cmd.index && endl)
  {
    stream.print("# ");
    stream.println(cmd.buff);
    parse(cmd);
    execute(cmd, stream);
    cmd = {};
    return true;
  }

  // put characters into buffer in specific conditions only
  if (_active && !endl && cmd.index < CLI_BUFF_SIZE - 1)
  {
    cmd.buff[cmd.index++] = c;
    cmd.buff[cmd.index] = '\0';
  }

  return false;
}

void Cli::parse(CliCmd& cmd)
{
  const char* DELIM = " \t";
  // ignore comments
  char* pos = std::strchr(cmd.buff, '#');
  if (pos)
  {
    *pos = '\0';
  }
  char* pch = std::strtok(cmd.buff, DELIM);
  size_t count = 0;
  while (pch)
  {
    cmd.args[count++] = pch;
    pch = std::strtok(nullptr, DELIM);
    if (count >= CLI_ARGS_SIZE) break;
  }
}

void Cli::execute(CliCmd& cmd, Stream::Printer& s)
{
  if (_interactive)
  {
    for (size_t i = 0; i < CLI_ARGS_SIZE; ++i)
    {
      if (!cmd.args[i]) break;
    }
  }

  if (!cmd.args[0]) return;

  const auto command = [&](const char* name) { return std::strcmp(cmd.args[0], name) == 0; };
  const bool armed = _model.isModeActive(MODE_ARMED);
  if ((armed && (command("exit") || command("reboot"))) ||
      ((armed || _model.state.accel.calibrationState != CALIBRATION_IDLE) &&
       (command("set") || command("load") || command("save") || command("defaults") ||
        command("preset") || (command("cal") && cmd.args[1]))))
  {
    s.println("Disarm and finish calibration first");
    return;
  }

  if (std::strcmp(cmd.args[0], "help") == 0)
  {
    static const char* const helps[] = {"available commands:", " help", " dump", " get param", " set param value ...",
                                        " cal [gyro]", " defaults", " save", " reboot", " scaler", " mixer", " stats",
                                        " status", " devinfo", " version", " logs", " gps [set_home|clear_home]",
                                        " resources",
                                        //" load", " eeprom",
                                        //" fsinfo", " fsformat", " log",
                                        nullptr};
    for (const char* const* ptr = helps; *ptr; ptr++)
    {
      s.println(*ptr);
    }
  }
  else if (std::strcmp(cmd.args[0], "version") == 0)
  {
    printVersion(s);
    s.println();
  }
#ifdef ESPFC_SERIAL_SOFT_0_WIFI
  else if (std::strcmp(cmd.args[0], "wifi") == 0)
  {
    Hal::WifiStatus status;
    Hal::Wifi::getStatus(status);
    s.print("ST IP4: tcp://");
    s.print(status.staIp);
    s.print(":");
    s.println(_model.config.wireless.port);
    s.print("ST MAC: ");
    s.println(status.staMac);
    s.print("AP IP4: tcp://");
    s.print(status.apIp);
    s.print(":");
    s.println(_model.config.wireless.port);
    s.print("AP MAC: ");
    s.println(status.apMac);
    s.print("STATUS: ");
    s.println(status.state);
    s.print("  MODE: ");
    s.println((int)status.mode);
    s.print("CHANNEL: ");
    s.println(status.channel);
  }
#endif
#ifdef ESPFC_SERIAL_SOFT_1_BLE
  else if (std::strcmp(cmd.args[0], "ble") == 0)
  {
    Hal::BleStatus status;
    Hal::Ble::getStatus(status);
    s.print("   MAC: ");
    s.println(status.mac);
    s.print("STATUS: ");
    s.println(!status.active ? "OFF" : !status.enabled ? "PAUSED" : status.connected ? "CONNECTED" : "ADVERTISING");
    s.print("   MTU: ");
    s.println(status.mtu);
  }
#endif
  else if (std::strcmp(cmd.args[0], "devinfo") == 0)
  {
    printVersion(s);
    s.println();

    s.print("cpu freq: ");
    s.print(Hal::Board::getCpuFreq());
    s.println(" MHz");

    s.print("  memory: cfg=");
    s.print(sizeof(ModelConfig));
    s.print(", state=");
    s.print(sizeof(ModelState));
    s.print(", free=");
    s.println(Hal::Board::getFreeHeap());
  }
  else if (std::strcmp(cmd.args[0], "get") == 0)
  {
    if (cmd.args[1] && std::strcmp(cmd.args[1], "mag_calibration") == 0)
    {
      // BF specific required by configurator
      s.print("mag_calibration = ");
      s.print(lrintf(_model.state.mag.calibrationOffset[0] * 10.f));
      s.print(",");
      s.print(lrintf(_model.state.mag.calibrationOffset[1] * 10.f));
      s.print(",");
      s.print(lrintf(_model.state.mag.calibrationOffset[2] * 10.f));
      s.println();
      return;
    }
    bool found = false;
    for (size_t i = 0; _params[i].name; ++i)
    {
      if (!cmd.args[1] || std::strstr(_params[i].name, cmd.args[1]) != nullptr)
      {
        print(boundParam(i), s);
        found = true;
      }
    }
    if (!found)
    {
      s.print("param not found: ");
      s.print(cmd.args[1]);
    }
    s.println();
  }
  else if (std::strcmp(cmd.args[0], "set") == 0)
  {
    if (!cmd.args[1])
    {
      s.println("param required");
      s.println();
      return;
    }
    bool found = false;
    for (size_t i = 0; _params[i].name; ++i)
    {
      if (std::strcmp(cmd.args[1], _params[i].name) == 0)
      {
        const bool angle = std::strcmp(cmd.args[1], "pid_level_angle_limit") == 0;
        const bool rate = std::strcmp(cmd.args[1], "pid_level_rate_limit") == 0;
        const bool small = std::strcmp(cmd.args[1], "arming_small_angle") == 0;
        if (angle || rate || small)
        {
          const auto value = toNumber(cmd.args[2]);
          if (!value || *value < (small ? 0 : 1) || *value > (angle ? 89 : rate ? 1998 : 180))
          {
            s.println("Invalid angle or rate limit");
            return;
          }
        }
        auto param = boundParam(i);
        param.update(cmd.args);
        print(param, s);
        found = true;
        break;
      }
    }
    if (!found)
    {
      s.print("param not found: ");
      s.println(cmd.args[1]);
    }
  }
  else if (std::strcmp(cmd.args[0], "dump") == 0)
  {
    s.println("defaults");
    for (size_t i = 0; _params[i].name; ++i)
    {
      print(boundParam(i), s);
    }
    s.println("save");
  }
  else if (std::strcmp(cmd.args[0], "sensor_hardware") == 0)
  {
    // BF specific required by configurator
    s.print("gyro: ");
    const auto* gyroAccNames = Device::GyroDevice::getNames();
    for (size_t i = 0; gyroAccNames[i]; ++i)
    {
      if (i) s.print(',');
      s.print(gyroAccNames[i]);
    }
    s.println();

    s.print("acc: ");
    for (size_t i = 0; gyroAccNames[i]; i++)
    {
      if (i) s.print(',');
      s.print(gyroAccNames[i]);
    }
    s.println();

    s.print("baro: ");
    const auto* baroNames = Device::BaroDevice::getNames();
    for (size_t i = 0; baroNames[i]; ++i)
    {
      if (i) s.print(',');
      s.print(baroNames[i]);
    }
    s.println();

    s.print("mag: ");
    const auto* magNames = Device::MagDevice::getNames();
    for (size_t i = 0; magNames[i]; ++i)
    {
      if (i) s.print(',');
      s.print(magNames[i]);
    }
    s.println();

    s.println("rangefinder: NONE");
    s.println("opticalflow: NONE");
  }
  else if (std::strcmp(cmd.args[0], "cal") == 0)
  {
    if (!cmd.args[1])
    {
      s.print(" gyro offset: ");
      s.print(_model.config.gyro.bias[0]);
      s.print(' ');
      s.print(_model.config.gyro.bias[1]);
      s.print(' ');
      s.print(_model.config.gyro.bias[2]);
      s.print(" [");
      s.print(Utils::toDeg(_model.state.gyro.bias[0]));
      s.print(' ');
      s.print(Utils::toDeg(_model.state.gyro.bias[1]));
      s.print(' ');
      s.print(Utils::toDeg(_model.state.gyro.bias[2]));
      s.println("]");

      s.print("accel offset: ");
      s.print(_model.config.accel.bias[0]);
      s.print(' ');
      s.print(_model.config.accel.bias[1]);
      s.print(' ');
      s.print(_model.config.accel.bias[2]);
      s.print(" [");
      s.print(_model.state.accel.bias[0]);
      s.print(' ');
      s.print(_model.state.accel.bias[1]);
      s.print(' ');
      s.print(_model.state.accel.bias[2]);
      s.println("]");

      s.print("  mag offset: ");
      s.print(_model.config.mag.offset[0]);
      s.print(' ');
      s.print(_model.config.mag.offset[1]);
      s.print(' ');
      s.print(_model.config.mag.offset[2]);
      s.print(" [");
      s.print(_model.state.mag.calibrationOffset[0]);
      s.print(' ');
      s.print(_model.state.mag.calibrationOffset[1]);
      s.print(' ');
      s.print(_model.state.mag.calibrationOffset[2]);
      s.println("]");

      s.print("   mag scale: ");
      s.print(_model.config.mag.scale[0]);
      s.print(' ');
      s.print(_model.config.mag.scale[1]);
      s.print(' ');
      s.print(_model.config.mag.scale[2]);
      s.print(" [");
      s.print(_model.state.mag.calibrationScale[0]);
      s.print(' ');
      s.print(_model.state.mag.calibrationScale[1]);
      s.print(' ');
      s.print(_model.state.mag.calibrationScale[2]);
      s.println("]");
    }
    else if (std::strcmp(cmd.args[1], "gyro") == 0)
    {
      if (!_model.isModeActive(MODE_ARMED)) _model.calibrateGyro();
      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "mag") == 0)
    {
      if (!_model.isModeActive(MODE_ARMED)) _model.calibrateMag();
      s.println("OK");
    }
    else
    {
      if (std::strcmp(cmd.args[1], "reset_accel") == 0 || std::strcmp(cmd.args[1], "reset_all") == 0)
      {
        _model.state.accel.health.invalidate();
        _model.state.accel.bias = {};
        s.println("OK");
      }
      if (std::strcmp(cmd.args[1], "reset_gyro") == 0 || std::strcmp(cmd.args[1], "reset_all") == 0)
      {
        _model.state.gyro.bias = {};
        s.println("OK");
      }
      if (std::strcmp(cmd.args[1], "reset_mag") == 0 || std::strcmp(cmd.args[1], "reset_all") == 0)
      {
        _model.state.mag.calibrationOffset = {};
        _model.state.mag.calibrationScale = {1.f, 1.f, 1.f};
        s.println("OK");
      }
    }
  }
  else if (std::strcmp(cmd.args[0], "gps") == 0)
  {
    if (cmd.args[1] && std::strcmp(cmd.args[1], "set_home") == 0)
    {
      const bool captured = _model.setGpsHome(true);

      s.println(
          captured
              ? "Home position set"
              : "Home unchanged: GPS not ready or home locked");
    }
    else if (cmd.args[1] && std::strcmp(cmd.args[1], "clear_home") == 0)
    {
      _model.state.gps.homeSet = false;
      s.println("Home position cleared");
    }
    else
    {
      printGpsStatus(s, true);
    }
  }
  else if (std::strcmp(cmd.args[0], "preset") == 0)
  {
    if (!cmd.args[1])
    {
      s.println("Available presets: scaler, modes, micrus, brobot");
    }
    else if (std::strcmp(cmd.args[1], "scaler") == 0)
    {
      _model.config.scaler[0].dimension = (ScalerDimension)(ACT_INNER_P | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
      _model.config.scaler[0].channel = 5;
      _model.config.scaler[0].minScale = 25; //%
      _model.config.scaler[0].maxScale = 400;

      _model.config.scaler[1].dimension = (ScalerDimension)(ACT_INNER_I | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
      _model.config.scaler[1].channel = 6;
      _model.config.scaler[1].minScale = 25; //%
      _model.config.scaler[1].maxScale = 400;

      _model.config.scaler[2].dimension = (ScalerDimension)(ACT_INNER_D | ACT_AXIS_PITCH | ACT_AXIS_ROLL);
      _model.config.scaler[2].channel = 7;
      _model.config.scaler[2].minScale = 25; //%
      _model.config.scaler[2].maxScale = 400;

      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "modes") == 0)
    {
      _model.config.conditions[0].id = MODE_ARMED;
      _model.config.conditions[0].ch = AXIS_AUX_1 + 0;
      _model.config.conditions[0].min = 1700;
      _model.config.conditions[0].max = 2100;

      _model.config.conditions[1].id = MODE_ANGLE;
      _model.config.conditions[1].ch = AXIS_AUX_1 + 0; // aux1
      _model.config.conditions[1].min = 1900;
      _model.config.conditions[1].max = 2100;

      _model.config.conditions[2].id = MODE_AIRMODE;
      _model.config.conditions[2].ch = 0; // aux1
      _model.config.conditions[2].min = (1700 - 900) / 25;
      _model.config.conditions[2].max = (2100 - 900) / 25;

      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "micrus") == 0)
    {
      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "brobot") == 0)
    {
      s.println("OK");
    }
    else
    {
      s.println("NOT OK");
    }
  }
  else if (std::strcmp(cmd.args[0], "load") == 0)
  {
    _model.load();
    s.println("OK");
  }
  else if (std::strcmp(cmd.args[0], "save") == 0)
  {
    _model.save();
    s.println("# Saved, type reboot to apply changes");
    s.println();
  }
  else if (std::strcmp(cmd.args[0], "scaler") == 0)
  {
    for (size_t i = 0; i < SCALER_COUNT; i++)
    {
      uint32_t mode = _model.config.scaler[i].dimension;
      if (!mode) continue;
      short c = _model.config.scaler[i].channel;
      float v = _model.state.input.ch[c];
      float min = _model.config.scaler[i].minScale * 0.01f;
      float max = _model.config.scaler[i].maxScale * 0.01f;
      float scale = Utils::map3(v, -1.f, 0.f, 1.f, min, min < 0 ? 0.f : 1.f, max);
      s.print("scaler: ");
      s.print(i);
      s.print(' ');
      s.print(mode);
      s.print(' ');
      s.print(min);
      s.print(' ');
      s.print(max);
      s.print(' ');
      s.print(v);
      s.print(' ');
      s.println(scale);
    }
  }
  else if (std::strcmp(cmd.args[0], "mixer") == 0)
  {
    const MixerConfig& mixer = _model.state.currentMixer;
    s.print("set mix_outputs ");
    s.println(mixer.count);
    Param p;
    for (size_t i = 0; i < MIXER_RULE_MAX; i++)
    {
      s.print("set mix_");
      s.print(i);
      s.print(' ');
      p.print(s, mixer.mixes[i]);
      s.println();
      if (mixer.mixes[i].src == MIXER_SOURCE_NULL) break;
    }
  }
  else if (std::strcmp(cmd.args[0], "status") == 0)
  {
    printVersion(s);
    s.println();
    s.println("STATUS: ");
    printStats(s);
    s.println();

    Device::GyroDevice* gyro = _model.state.gyro.dev;
    Device::BaroDevice* baro = _model.state.baro.dev;
    Device::MagDevice* mag = _model.state.mag.dev;
    s.print("     devices: ");
    if (gyro)
    {
      s.print(Device::GyroDevice::getName(gyro->getType()));
      s.print('/');
      s.print(Hal::BusDevice::getName(gyro->getBus()->getType()));
    }
    else
    {
      s.print("NO GYRO");
    }

    if (baro)
    {
      s.print(", ");
      s.print(Device::BaroDevice::getName(baro->getType()));
      s.print('/');
      s.print(Hal::BusDevice::getName(baro->getBus()->getType()));
    }

    if (mag)
    {
      s.print(", ");
      s.print(Device::MagDevice::getName(mag->getType()));
      s.print('/');
      s.print(Hal::BusDevice::getName(mag->getBus()->getType()));
    }

    if (_model.state.gps.present)
    {
      s.print(", GPS");
    }
    s.println();

    const auto gRate = _model.state.gyro.timer.rate;
    const auto lRate = _model.state.loopTimer.rate;
    const auto aRate = _model.state.accel.timer.rate;

    float gyroDelay = Utils::estimateFilterDelay(_model.config.gyro.filter, lRate) +
                      Utils::estimateFilterDelay(_model.config.gyro.filter2, lRate) +
                      Utils::estimateFilterDelay(_model.config.gyro.filter3, gRate);
    float imuDelay =
        gyroDelay + Utils::estimateFilterDelay(FilterConfig(FILTER_PT1, aRate / GYRO_FUSION_LPF_DIV), aRate);
    float accelDelay = Utils::estimateFilterDelay(_model.config.accel.filter, aRate);
    float qDelay = Utils::estimateFilterDelay(FilterConfig(FILTER_BIQUAD, 20), aRate);

    s.print("     filters: ");
    s.print("gyro: ");
    s.print(gyroDelay * 1000.f, 1);
    s.print(" ms, accel: ");
    s.print(accelDelay * 1000.f, 1);
    s.print(" ms, imu: ");
    s.print(imuDelay * 1000.f, 1);
    s.print(" ms, q: ");
    s.print(qDelay * 1000.f, 1);
    s.println();

    s.print("       input: ");
    s.print(_model.state.input.frameRate);
    s.print(" Hz, ");
    s.print(_model.state.input.autoFreq);
    s.print(" Hz, ");
    s.print(_model.state.input.autoFactor);
    s.print(", ");
    s.print(_model.state.input.autoThrottleFreq);
    s.print(" Hz, ");
    s.println(_model.state.input.autoThrottleFactor);

    // clang-format off
    static const char* armingDisableNames[] = {
      "NO_GYRO", "FAILSAFE", "RX_FAILSAFE", "BAD_RX_RECOVERY", "BOXFAILSAFE", "RUNAWAY_TAKEOFF", "CRASH_DETECTED",
      "THROTTLE", "ANGLE", "BOOT_GRACE_TIME", "NOPREARM", "LOAD", "CALIBRATING", "CLI", "CMS_MENU", "BST",
      "MSP", "PARALYZE", "GPS", "RESC", "RPMFILTER", "REBOOT_REQUIRED", "DSHOT_BITBANG", "ACC_CALIBRATION",
      "MOTOR_PROTOCOL", "CRASHFLIP", "ALTHOLD", "POSHOLD", "AUTOPILOT", "ARM_SWITCH"
    };
    // clang-format on
    constexpr size_t armingDisableNamesLength = std::size(armingDisableNames);
    static_assert(armingDisableNamesLength == ARMING_DISABLED_FLAGS_COUNT,
                  "armingDisableNamesLength != ARMING_DISABLED_FLAGS_COUNT");

    s.print("   arm flags:");
    for (size_t i = 0; i < armingDisableNamesLength; i++)
    {
      if (_model.state.mode.armingDisabledFlags & (1 << i))
      {
        s.print(' ');
        s.print(armingDisableNames[i]);
      }
    }
    s.println();
    s.print(" rescue mode: ");
    s.print(_model.state.mode.rescueConfigMode);
    s.println();

    s.print("      uptime: ");
    s.print(millis() * 0.001, 1);
    s.println();
  }
  else if (std::strcmp(cmd.args[0], "resources") == 0)
  {
    if (armed)
    {
      s.println("Disarm before reading resources");
      return;
    }

    printResources(s);
  }
  else if (std::strcmp(cmd.args[0], "stats") == 0)
  {
    printVersion(s);
    s.println();
    printStats(s);
    s.println();
    for (int i = 0; i < COUNTER_COUNT; ++i)
    {
      StatCounter c = (StatCounter)i;
      int time = lrintf(_model.state.stats.getTime(c));
      float load = _model.state.stats.getLoad(c);
      int freq = lrintf(_model.state.stats.getFreq(c));
      int real = lrintf(_model.state.stats.getReal(c));
      if (freq == 0) continue;

      s.print(_model.state.stats.getName(c));
      s.print(": ");
      if (time < 100) s.print(' ');
      if (time < 10) s.print(' ');
      s.print(time);
      s.print("us,  ");

      if (real < 100) s.print(' ');
      if (real < 10) s.print(' ');
      s.print(real);
      s.print("us/i,  ");

      if (load < 10) s.print(' ');
      s.print(load, 1);
      s.print("%,  ");

      if (freq < 1000) s.print(' ');
      if (freq < 100) s.print(' ');
      if (freq < 10) s.print(' ');
      s.print(freq);
      s.print(" Hz");
      s.println();
    }
    s.print("  TOTAL: ");
    s.print((int)(_model.state.stats.getCpuTime()));
    s.print("us, ");
    s.print(_model.state.stats.getCpuLoad(), 1);
    s.print("%");
    s.println();
    const auto& timing = _model.state.stats;

    s.println();
    s.println("Scheduler diagnostics");

    s.print("Gyro target period (us): ");
    s.println(_model.state.gyro.timer.interval);

    s.print("PID target period (us): ");
    s.println(_model.state.loopTimer.interval);

    s.print("Mixer target period (us): ");
    s.println(_model.state.mixer.timer.interval);

    s.print("Receiver target rate (Hz): ");
    s.println(_model.state.input.timer.rate);

    s.print("Gyro timing samples: ");
    s.println(timing.gyroSamples());

    s.print("Minimum gyro period (us): ");
    s.println(timing.gyroMinPeriod());

    s.print("Maximum gyro period (us): ");
    s.println(timing.gyroMaxPeriod());

    s.print("Maximum gyro period error (us): ");
    s.println(timing.gyroMaxError());

    s.print("Gyro long gaps: ");
    s.println(timing.gyroLongGaps());

    const auto& health = _model.state.gyro.health;

    printSensorHealth(s, micros());

    const uint32_t altitudeNow = micros();
    const auto& altitudeHealth = _model.state.altitude.health;

    s.println();
    s.println("Altitude diagnostics");

    s.print("Barometer active: ");
    s.println(_model.baroActive() ? "YES" : "NO");

    s.print("Barometer bias samples remaining: ");
    s.println(_model.state.baro.altitudeBiasSamples);

    s.print("Barometer telemetry ready: ");
    s.println(_model.baroTelemetryReady(altitudeNow) ? "YES" : "NO");

    s.print("Barometer accepted samples: ");
    s.println(altitudeHealth.sequence);

    s.print("Barometer consecutive good samples: ");
    s.println(static_cast<unsigned int>(altitudeHealth.goodSamples));

    s.print("Altitude health invalidations: ");
    s.println(altitudeHealth.errors);

    s.print("Latest accepted barometer age (us): ");

    if (altitudeHealth.sequence != 0u)
    {
      s.println(uint32_t(altitudeNow - altitudeHealth.lastBaro));
    }
    else
    {
      s.println("N/A");
    }

    s.print("Altitude estimator fresh: ");
    s.println(altitudeHealth.readyAt(altitudeNow) ? "YES" : "NO");

    s.print("Altitude blocked: ");
    s.println(altitudeHealth.blocked ? "YES" : "NO");

s.println();
s.println("Multicore synchronization");

s.print("Flight-state owners: ");
s.println(1);

s.print("Missed gyro notifications: ");
s.println(health.missed);

s.print("Gyro timer timeouts: ");
s.println(health.timeouts);

s.print("Dropped timing samples: ");
s.println(timing.gyroQueueDrops());

s.print("Dropped timing results: ");
s.println(health.resultDrops);

s.print("Mean gyro timing error (us): ");

if (health.meanAvailable)
{
  s.println(health.meanError);
}
else
{
  s.println("N/A");
}
  }
  else if (std::strcmp(cmd.args[0], "reboot") == 0 || std::strcmp(cmd.args[0], "exit") == 0)
  {
    _active = false;
    _interactive = false;
    Hardware::restart(_model);
  }
  else if (std::strcmp(cmd.args[0], "defaults") == 0)
  {
    _model.resetToDefaults();
  }
  else if (std::strcmp(cmd.args[0], "motors") == 0)
  {
    s.print("count: ");
    s.println(getMotorCount());
    for (size_t i = 0; i < 8; i++)
    {
      s.print(i);
      s.print(": ");
      if (i >= OUTPUT_CHANNELS || _model.config.pin[i + PIN_OUTPUT_0] == -1)
      {
        s.print(-1);
        s.print(' ');
        s.println(0);
      }
      else
      {
        s.print(_model.config.pin[i + PIN_OUTPUT_0]);
        s.print(' ');
        s.println(_model.state.output.us[i]);
      }
    }
  }
  else if (std::strcmp(cmd.args[0], "logs") == 0)
  {
    s.print(_model.logger.c_str());
    s.print("usage: ");
    s.println(_model.logger.length());
  }
  else if (std::strcmp(cmd.args[0], "tuning") == 0)
  {
    const auto& st = _model.config.simplifiedTuning;
    const auto& pid = _model.config.pid;
    PidConfig res[3] = {pid[0], pid[1], pid[2]};
    _model.calculateSimplifiedPids(st, res);
    // clang-format off
    s.print("X: "); s.print(st.pidsMode); s.print(", M: "); s.print(st.masterMultiplier); 
    s.print(", R/P: "); s.println(st.rollPitchRatio);
    s.print("PI: "); s.print(st.piGain); s.print(", I: "); s.print(st.iGain);
    s.print(", D: "); s.print(st.dGain); s.print(", FF: "); s.print(st.ffGain);
    s.print(", DM: "); s.print(st.dMaxGain); s.print(", PPI: "); s.println(st.pitchPiGain);
    s.println("X  P  I  D  F");
    for (size_t i = 0; i < AXIS_COUNT_RPY; i++)
    {
      s.print(i); s.print(" "); s.print(pid[i].P); s.print(" "); s.print(pid[i].I);
      s.print(" "); s.print(pid[i].D); s.print(" "); s.println(pid[i].F);
      s.print(' '); s.print(" "); s.print(res[i].P); s.print(" "); s.print(res[i].I);
      s.print(" "); s.print(res[i].D); s.print(" "); s.println(res[i].F);
    }
    auto [pidOk, gyroOk, dtermOk] = _model.validateSimplifiedTuning();
    s.print("VALID: "); s.println(pidOk ? "OK" : "NOK"); s.println();

    const auto& gyro = _model.config.gyro;
    int16_t glpf1 = gyro.filter.freq;
    int16_t glpf2 = gyro.filter2.freq;
    int16_t gmin = gyro.dynLpfFilter.cutoff;
    int16_t gmax = gyro.dynLpfFilter.freq;
    _model.calculateSimplifiedGyroFilters(st.gyroFilterMultiplier, glpf1, glpf2, gmin, gmax);
    s.print("Gyro: "); s.print(st.gyroFilter); s.print(", gain: "); s.println(st.gyroFilterMultiplier);
    s.println("lpf1 lpf2 dmin dmax");
    s.print(gyro.filter.freq); s.print("  "); s.print(gyro.filter2.freq); s.print("  "); 
    s.print(gyro.dynLpfFilter.cutoff); s.print("  "); s.println(gyro.dynLpfFilter.freq);
    s.print(glpf1); s.print("  "); s.print(glpf2); s.print("  "); s.print(gmin); s.print("  "); s.println(gmax);
    s.print("VALID: "); s.println(gyroOk ? "OK" : "NOK"); s.println();

    const auto& dterm = _model.config.dterm;
    int16_t dlpf1 = dterm.filter.freq;
    int16_t dlpf2 = dterm.filter2.freq;
    int16_t dmin = dterm.dynLpfFilter.cutoff;
    int16_t dmax = dterm.dynLpfFilter.freq;
    _model.calculateSimplifiedDtermFilters(st.dtermFilterMultiplier, dlpf1, dlpf2, dmin, dmax);
    s.print("Dterm: "); s.print(st.dtermFilter); s.print(", gain: "); s.println(st.dtermFilterMultiplier);
    s.println("lpf1 lpf2 dmin dmax");
    s.print(dterm.filter.freq); s.print("  "); s.print(dterm.filter2.freq); s.print("  ");
    s.print(dterm.dynLpfFilter.cutoff); s.print("  "); s.println(dterm.dynLpfFilter.freq);
    s.print(dlpf1); s.print("  "); s.print(dlpf2); s.print("  "); s.print(dmin); s.print("  "); s.println(dmax);
    s.print("VALID: "); s.println(dtermOk ? "OK" : "NOK");
    // clang-format on
  }
#ifdef USE_FLASHFS
  else if (std::strcmp(cmd.args[0], "flash") == 0)
  {
    if (!cmd.args[1])
    {
      size_t total = flashfsGetSize();
      size_t used = flashfsGetOffset();
      s.printf("total: %zu\r\n", total);
      s.printf(" used: %zu\r\n", used);
      s.printf(" free: %zu\r\n", total - used);
    }
    else if (std::strcmp(cmd.args[1], "partitions") == 0)
    {
      Hal::FlashPartitionInfo partitions[16];
      const size_t count = Hal::Flash::getPartitions(partitions, 16);
      s.println("ESP32 Partition table:");
      s.println("| Type | Sub |  Offset  |   Size   |       Label      |");
      s.println("| ---- | --- | -------- | -------- | ---------------- |");
      for (size_t i = 0; i < count; i++)
      {
        const auto& p = partitions[i];
        s.printf("|  %02x  | %02x  | 0x%06X | 0x%06X | %-16s |", p.type, p.subtype, p.address, p.size, p.label);
        s.println();
      }
    }
    else if (std::strcmp(cmd.args[1], "journal") == 0)
    {
      const FlashfsRuntime* flashfs = flashfsGetRuntime();
      FlashfsJournalItem journal[16];
      flashfsJournalLoad(journal, 0, 16);
      for (size_t i = 0; i < 16; i++)
      {
        const auto& it = journal[i];
        const auto& itr = flashfs->journal[i];
        s.printf("%02zu: %08X : %08X / %08X : %08X\r\n", i, it.logBegin, it.logEnd, itr.logBegin, itr.logEnd);
      }
      s.printf("current: %u\r\n", flashfs->journalIdx);
    }
    else if (std::strcmp(cmd.args[1], "erase") == 0)
    {
      flashfsEraseCompletely();
      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "test") == 0)
    {
      const char* data = "flashfs-test";
      flashfsWrite((const uint8_t*)data, strlen(data), true);
      flashfsFlushAsync(true);
      flashfsClose();
      s.println("OK");
    }
    else if (std::strcmp(cmd.args[1], "print") == 0)
    {
      size_t addr = 0;
      if (cmd.args[2])
      {
        addr = toNumber(cmd.args[2]).value_or(0);
      }
      size_t size = 0;
      if (cmd.args[3])
      {
        size = toNumber(cmd.args[3]).value_or(0);
      }
      size = std::clamp<size_t>(size, 8u, 128 * 1024u);
      size_t chunk_size = 256;

      auto data = std::make_unique<uint8_t[]>(chunk_size);
      while (size)
      {
        size_t len = std::min(size, chunk_size);
        flashfsReadAbs(addr, data.get(), len);
        s.write(data.get(), len);

        if (size > chunk_size)
        {
          size -= chunk_size;
          addr += chunk_size;
        }
        else
          break;
      }
      s.println();
    }
    else
    {
      s.println("wrong param!");
    }
  }
#endif
  else
  {
    s.print(_interactive ? "unknown command: " : "ERR_CMD_NA: ");
    s.println(cmd.args[0]);
  }
  s.println();
}

void Cli::print(const Param& param, Stream::Printer& s) const
{
  s.print("set ");
  s.print(param.name);
  s.print(' ');
  param.print(s);
  s.println();
}

static constexpr const char* const gnssNames[] = {" GPS", "SBAS", "GALI", "BEID", "IMES", "QZSS", "GLON"};
static constexpr const char* const qualityNames[] = {"no_signal", "searching",    "acquired",     "unusable",
                                                     "locked",    "fully_locked", "fully_locked", "fully_locked"};
static constexpr const char* const usedNames[] = {" No", "Yes"};

static const char* const getGnssName(size_t num)
{
  constexpr size_t gnssNamesMax = sizeof(gnssNames) / sizeof(gnssNames[0]);
  if (num < gnssNamesMax) return gnssNames[num];
  return "?";
}

static const char* const getQualityName(size_t num)
{
  constexpr size_t qualityNamesMax = sizeof(qualityNames) / sizeof(qualityNames[0]);
  if (num < qualityNamesMax) return qualityNames[num];
  return "?";
}

static const char* const getUsedName(size_t num)
{
  constexpr size_t usedNamesMax = sizeof(usedNames) / sizeof(usedNames[0]);
  if (num < usedNamesMax) return usedNames[num];
  return "?";
}

void Cli::printGpsStatus(Stream::Printer& s, bool full) const
{
  s.println("GPS STATUS:");
  const auto& gps = _model.state.gps;
  const uint32_t now = micros();

  s.print("  Detected family: ");

  switch (gps.support.version)
  {
    case GPS_M8:
      s.println("M8");
      break;

    case GPS_M9:
      s.println("M9");
      break;

    case GPS_F9:
      s.println("F9");
      break;

    case GPS_M10:
      s.println("M10");
      break;

    default:
      s.println("UNKNOWN");
      break;
  }

  s.print("  Protocol major: ");

  if (gps.support.protVerMajor > 0)
    s.println(gps.support.protVerMajor);
  else
    s.println("UNKNOWN");

  s.print("  Data: ");

  if (!_model.isFeatureActive(FEATURE_GPS))
    s.println("DISABLED");
  else if (!gps.present)
    s.println("RECEIVER UNAVAILABLE");
  else if (!gps.diagnosticSampleSeen)
    s.println("NO POSITION SAMPLE");
  else if (!gps.diagnosticFresh(now))
    s.println("STALE");
  else if (gps.diagnosticRepeated)
    s.println("REPEATED MEASUREMENT");
  else if (gps.diagnosticOutOfOrder)
    s.println("INVALID GPS MEASUREMENT ORDER");
  else if (!gps.diagnosticCoordinatesValid())
    s.println("INVALID COORDINATES");
  else if (!gps.fix || gps.fixType != 3)
    s.println("NO VALID 3D FIX");
  else
    s.println("CURRENT 3D FIX");

  s.print("  Position Hold: ");

  if (!Control::POSITION_AXES.valid())
  {
    s.println("AXES UNVERIFIED");
  }
  else if (_model.isModeActive(MODE_POSITION_HOLD) &&
           _model.positionRoute.active(now))
  {
    s.println("ACTIVE");
  }
  else
  {
    switch (_model.positionRoute.status())
    {
      case Control::PositionRouteStatus::DISABLED:
        s.println("DISABLED");
        break;

      case Control::PositionRouteStatus::AXES_UNVERIFIED:
        s.println("AXES UNVERIFIED");
        break;

      case Control::PositionRouteStatus::INVALID_SWITCH:
        s.println("INVALID SWITCH");
        break;

      case Control::PositionRouteStatus::WAITING_FOR_RELEASE:
        s.println("WAITING FOR RELEASE");
        break;

      case Control::PositionRouteStatus::WAITING_FOR_REQUEST:
        s.println("WAITING FOR REQUEST");
        break;

      case Control::PositionRouteStatus::PREREQUISITE_LOST:
        s.println("PREREQUISITE LOST");
        break;

      case Control::PositionRouteStatus::CONTROLLER_REJECTED:
        s.println("CONTROLLER REJECTED");
        break;

      case Control::PositionRouteStatus::INVALID_TRANSFORM:
        s.println("INVALID TRANSFORM");
        break;

      case Control::PositionRouteStatus::ACTIVE:
        s.println("STALE OR INACTIVE");
        break;

      default:
        s.println("UNKNOWN");
        break;
    }
  }

  bool positionRequested = false;

  const bool positionSwitchValid =
      _model.positionSwitch(positionRequested);

  s.print("  Position switch: ");

  if (!positionSwitchValid)
  {
    s.println("UNAVAILABLE");
  }
  else
  {
    s.println(
        positionRequested ? "ON" : "OFF");
  }

  Control::PositionHoldOutput positionOutput;

  if (_model.isModeActive(MODE_POSITION_HOLD) &&
      _model.positionRoute.diagnostics(
          now,
          positionOutput))
  {
    s.print("  Position target north (m): ");
    s.println(positionOutput.target.north, 3);

    s.print("  Position target east (m): ");
    s.println(positionOutput.target.east, 3);

    s.print("  Position error north (m): ");
    s.println(positionOutput.error.north, 3);

    s.print("  Position error east (m): ");
    s.println(positionOutput.error.east, 3);

    s.print("  Position frame ID: ");
    s.println(positionOutput.frameId);

    s.print("  Position integral frozen: ");
    s.println(
        positionOutput.integralFrozen
            ? "YES"
            : "NO");

    s.print("  Position acceleration limited: ");
    s.println(
        positionOutput.accelerationLimited
            ? "YES"
            : "NO");
  }
  else
  {
    s.println("  Position target: N/A");
  }
  s.print("  Navigation: ");

  const auto& nav = gps.navigation;

  if (!_model.isFeatureActive(FEATURE_GPS))
  {
    s.println("DISABLED");
  }
  else if (!gps.present)
  {
    s.println("NO RECEIVER");
  }
  else if (!gps.diagnosticSampleSeen)
  {
    s.println("NO SAMPLE");
  }
  else if (!gps.diagnosticFresh(now) ||
           uint32_t(now - gps.lastMsgTs) >=
               GpsNavigationState::TIMEOUT_US)
  {
    s.println("STALE");
  }
  else if (_model.gpsNavigationReady(now))
  {
    s.println("READY");
  }
  else
  {
    switch (nav.status)
    {
      case GpsNavigationStatus::NO_SAMPLE:
        s.println("NO SAMPLE");
        break;

      case GpsNavigationStatus::NO_RECEIVER:
        s.println("NO RECEIVER");
        break;

      case GpsNavigationStatus::NO_FIX:
        s.println("NO VALID 3D FIX");
        break;

      case GpsNavigationStatus::INVALID_COORDINATES:
        s.println("INVALID COORDINATES");
        break;

      case GpsNavigationStatus::INSUFFICIENT_SATELLITES:
        s.println("INSUFFICIENT SATELLITES");
        break;

      case GpsNavigationStatus::HORIZONTAL_ACCURACY:
        s.println("POOR HORIZONTAL ACCURACY");
        break;

      case GpsNavigationStatus::SPEED_ACCURACY:
        s.println("POOR SPEED ACCURACY");
        break;

      case GpsNavigationStatus::DUPLICATE:
        s.println("DUPLICATE SAMPLE");
        break;

      case GpsNavigationStatus::OUT_OF_ORDER:
        s.println("OUT OF ORDER");
        break;

      case GpsNavigationStatus::INVALID_TIME:
        s.println("INVALID GPS TIME");
        break;

      case GpsNavigationStatus::STALE:
        s.println("STALE");
        break;

      case GpsNavigationStatus::POSITION_JUMP:
        s.println("POSITION JUMP");
        break;

      case GpsNavigationStatus::RECOVERING:
        s.println("RECOVERING");
        break;

      case GpsNavigationStatus::READY:
        s.println("QUALITY REQUIREMENTS NOT MET");
        break;

      default:
        s.println("UNKNOWN");
        break;
    }
  }

  s.print("  Navigation samples: ");
  s.print(nav.goodSamples);
  s.print("/");
  s.println(GpsNavigationState::REQUIRED_SAMPLES);

  s.print("  Horizontal accuracy (mm): ");
  s.println(gps.accuracy.horizontal);

  s.print("  Speed accuracy (mm/s): ");
  s.println(gps.accuracy.speed);

  s.print("  Duplicate samples: ");
  s.println(nav.duplicateCount);

  s.print("  Out-of-order samples: ");
  s.println(nav.outOfOrderCount);

  s.print("  Position jumps: ");
  s.println(nav.jumpCount);

  s.print("  Navigation timeouts: ");
  s.println(nav.staleCount);
  const auto& horizontal =
      gps.navigation.horizontal;

  s.print("  Horizontal estimator: ");

  if (!_model.isFeatureActive(FEATURE_GPS))
  {
    s.println("DISABLED");
  }
  else if (!_model.gpsNavigationReady(now))
  {
    s.println("GPS UNAVAILABLE");
  }
  else if (_model.horizontalEstimateReady(now))
  {
    s.println("READY");
  }
  else
  {
    switch (horizontal.status())
    {
      case Utils::HorizontalStatus::UNAVAILABLE:
        s.println("UNAVAILABLE");
        break;

      case Utils::HorizontalStatus::INITIALIZING:
        s.println("INITIALIZING");
        break;

      case Utils::HorizontalStatus::STALE:
        s.println("STALE");
        break;

      case Utils::HorizontalStatus::INVALID_COORDINATES:
        s.println("INVALID COORDINATES");
        break;

      case Utils::HorizontalStatus::INVALID_VELOCITY:
        s.println("INVALID VELOCITY");
        break;

      case Utils::HorizontalStatus::INVALID_INTERVAL:
        s.println("INVALID INTERVAL");
        break;

      case Utils::HorizontalStatus::OUTSIDE_LOCAL_FRAME:
        s.println("OUTSIDE LOCAL FRAME");
        break;

      case Utils::HorizontalStatus::INNOVATION_REJECTED:
        s.println("INNOVATION REJECTED");
        break;

      case Utils::HorizontalStatus::NUMERIC_ERROR:
        s.println("NUMERIC ERROR");
        break;

      case Utils::HorizontalStatus::READY:
        s.println("STALE");
        break;

      default:
        s.println("UNKNOWN");
        break;
    }
  }

  s.print("  Horizontal samples: ");
  s.print(horizontal.acceptedSamples());
  s.print("/");
  s.println(Utils::HorizontalEstimator::REQUIRED_SAMPLES);

  s.print("  Horizontal frame ID: ");
  s.println(horizontal.frameId());

  s.print("  Horizontal innovation rejects: ");
  s.println(horizontal.innovationRejects());

  s.print("  Horizontal timeouts: ");
  s.println(horizontal.timeouts());

  if (_model.horizontalEstimateReady(now))
  {
    const auto& position =
        horizontal.position();

    const auto& velocity =
        horizontal.velocity();

    s.print("  North position (m): ");
    s.println(position.north, 3);

    s.print("  East position (m): ");
    s.println(position.east, 3);

    s.print("  North velocity (m/s): ");
    s.println(velocity.north, 3);

    s.print("  East velocity (m/s): ");
    s.println(velocity.east, 3);

    s.print("  Horizontal innovation (m): ");
    s.println(horizontal.innovationM(), 3);

    s.print("  Horizontal interval (ms): ");
    s.println(horizontal.intervalMs());

    s.print("  Horizontal age (ms): ");
    s.println(
        uint32_t(now - horizontal.lastUpdateUs()) /
        1000u);
  }
  else
  {
    s.println("  Horizontal estimate: N/A");
  }

  s.print("  Sample age: ");

  if (gps.diagnosticSampleSeen && !gps.diagnosticExpired)
  {
    s.print(uint32_t(now - gps.lastMsgTs) / 1000u);
    s.println(" ms");
  }
  else
  {
    s.println("N/A");
  }

  s.print("  Last satellite count: ");
  s.println(gps.numSats);

  s.print("  Last receiver fix type: ");
  s.println(gps.fixType);

  if (!_model.gpsDiagnosticReady(now))
  {
    s.println("  Current position: N/A");
    return;
  }

  s.print("   Lat: ");
  s.print(_model.state.gps.location.raw.lat);
  s.print(" (");
  s.print(_model.state.gps.location.raw.lat * 1e-7f, 7);
  s.print(" deg)");
  s.println();

  s.print("   Lon: ");
  s.print(_model.state.gps.location.raw.lon);
  s.print(" (");
  s.print(_model.state.gps.location.raw.lon * 1e-7f, 7);
  s.print(" deg)");
  s.println();

  s.print("Height: ");
  s.print(_model.state.gps.location.raw.height);
  s.print(" (");
  s.print(_model.state.gps.location.raw.height * 0.001f);
  s.print(" m)");
  s.println();

  s.print(" Speed: ");
  s.print(_model.state.gps.velocity.raw.groundSpeed);
  s.print(" (");
  s.print(_model.state.gps.velocity.raw.groundSpeed * 0.001f);
  s.print(" m/s, ");
  s.print(_model.state.gps.velocity.raw.groundSpeed * 0.0036f);
  s.print(" km/h)");
  s.println();

  s.print("  Course over ground: ");
  s.print(_model.state.gps.velocity.raw.heading);
  s.print(" (");
  s.print(_model.state.gps.velocity.raw.heading * 0.00001f);
  s.print(" deg)");
  s.println();

  s.print("  Accu: ");
  s.print(_model.state.gps.accuracy.horizontal * 0.001f);
  s.print(" m, ");
  s.print(_model.state.gps.accuracy.vertical * 0.001f);
  s.print(" m, ");
  s.print(_model.state.gps.accuracy.speed * 0.001f);
  s.print(" m/s, ");
  s.print(_model.state.gps.accuracy.heading * 0.00001f);
  s.print(" deg, pDOP: ");
  s.print(_model.state.gps.accuracy.pDop * 0.01f);
  s.println();

  if (gps.diagnosticUtcValid)
  {
    const GpsDateTime& gdt = gps.dateTime;

    s.printf("  Time: %04d-%02d-%02d %02d:%02d:%02d.%03d UTC",
             gdt.year, gdt.month, gdt.day, gdt.hour,
             gdt.minute, gdt.second, gdt.msec);
    s.println();
  }
  else
  {
    s.println("  Time: N/A");
  }

  s.print("  Rate: ");

  if (gps.interval > 0u)
  {
    s.print(1000000.0f / gps.interval, 1);
    s.println(" Hz");
  }
  else
  {
    s.println("N/A");
  }

  s.print("  Satellite channels: ");
  s.println(gps.numCh);

  s.printf("GNSS  ID Sig Used Quality");
  s.println();
  for (size_t i = 0; i < _model.state.gps.numCh; i++)
  {
    const GpsSatelite& sv = _model.state.gps.svinfo[i];
    s.printf("%s %3d %3d  %s %s", getGnssName(sv.gnssId), sv.id, sv.cno, getUsedName(sv.quality.svUsed),
             getQualityName(sv.quality.qualityInd));
    s.println();
  }
  s.println("Home:");
  if (_model.state.gps.homeSet)
  {
    s.print("  Lat:  ");
    s.print(_model.state.gps.location.home.lat);
    s.print(" (");
    s.print(_model.state.gps.location.home.lat * 1e-7f, 7);
    s.println(")");

    s.print("  Lon:  ");
    s.print(_model.state.gps.location.home.lon);
    s.print(" (");
    s.print(_model.state.gps.location.home.lon * 1e-7f, 7);
    s.println(")");

    s.print("  Dist: ");
    s.print(_model.state.gps.distanceToHome, 2);
    s.println(" m");

    s.print("  Bear: ");
    s.print(Utils::toDeg(_model.state.gps.directionToHome), 2);
    s.println(" deg");
  }
  else
  {
    s.println("  Not set");
  }
}

void Cli::printVersion(Stream::Printer& s) const
{
  s.print(boardIdentifier);
  s.print(' ');
  s.print(targetName);
  s.print(' ');
  s.print(targetVersion);
  s.print(' ');
  s.print(shortGitRevision);
  s.print(' ');
  s.print(buildDate);
  s.print(' ');
  s.print(buildTime);
  s.print(" api=");
  s.print(API_VERSION_MAJOR);
  s.print('.');
  s.print(API_VERSION_MINOR);
  s.print(" gcc=");
  s.print(__VERSION__);
  s.print(" std=");
  s.print(__cplusplus);
}

void Cli::printSensorHealth(
    Stream::Printer& s,
    uint32_t now) const
{
  const auto& gyro = _model.state.gyro.health;
  const auto& accel = _model.state.accel.health;

  const uint32_t loopPeriod =
      _model.state.loopTimer.interval;

  const uint32_t accelPeriod =
      _model.state.accel.timer.interval;

  s.println();
  s.println("Gyroscope acquisition");

  s.print("Gyro configured: ");
  s.println(gyro.configured ? "YES" : "NO");

  s.print("Latest gyro read valid: ");
  s.println(gyro.valid ? "YES" : "NO");

  s.print("Gyro control ready: ");
  s.println(
      gyro.readyAt(now, loopPeriod) ? "YES" : "NO");

  s.print("Gyro fault latched: ");
  s.println(gyro.fault ? "YES" : "NO");

  s.print("Successful gyro reads: ");
  s.println(gyro.good);

  s.print("Failed gyro reads: ");
  s.println(gyro.bad);

  s.print("Rejected control cycles: ");
  s.println(gyro.rejected);

  s.print("Maximum gyro read time (us): ");
  s.println(gyro.maxReadTime);

  s.print("Latest gyro sample age (us): ");

  if (gyro.good)
  {
    s.println(uint32_t(now - gyro.last));
  }
  else
  {
    s.println("N/A");
  }

  s.print("Controller age (us): ");

  if (gyro.controlled)
  {
    s.println(uint32_t(now - gyro.control));
  }
  else
  {
    s.println("N/A");
  }

  s.print("Controller deadline (us): ");

  if (loopPeriod &&
      loopPeriod <= UINT32_MAX /
          Utils::GyroHealth::DEADLINE_PERIODS)
  {
    s.println(
        loopPeriod *
        Utils::GyroHealth::DEADLINE_PERIODS);
  }
  else
  {
    s.println("N/A");
  }

  s.println();
  s.println("Accelerometer acquisition");

  s.print("Accelerometer active: ");
  s.println(_model.accelActive() ? "YES" : "NO");

  s.print("Latest accelerometer read valid: ");
  s.println(accel.valid ? "YES" : "NO");

  s.print("Successful accelerometer reads: ");
  s.println(accel.good);

  s.print("Accelerometer read failures: ");
  s.println(accel.bad);

  s.print("Consecutive accelerometer failures: ");
  s.println(accel.consecutiveErrors);

  s.print("Invalid acceleration samples: ");
  s.println(accel.invalidSamples);

  s.print("Accelerometer age (us): ");

  if (accel.good)
  {
    s.println(uint32_t(now - accel.last));
  }
  else
  {
    s.println("N/A");
  }

  s.print("Accelerometer deadline (us): ");

  if (accelPeriod &&
      accelPeriod <= UINT32_MAX /
          Utils::AccelHealth::MAX_AGE_PERIODS)
  {
    s.println(
        accelPeriod *
        Utils::AccelHealth::MAX_AGE_PERIODS);
  }
  else
  {
    s.println("N/A");
  }

  s.print("Fusion sample age (us): ");

  if (accel.fused)
  {
    s.println(uint32_t(now - accel.lastFusion));
  }
  else
  {
    s.println("N/A");
  }

  s.print("Gravity aligned: ");
  s.println(accel.aligned ? "YES" : "NO");
  s.print("Gravity correction rejected: ");
  s.println(accel.rejectedCorrections);
  s.print("Gyro-only time (us): ");
  s.println(accel.coastUs);
  s.print("Level config valid: ");
  s.println(_model.levelConfigValid() ? "YES" : "NO");
  s.print("Attitude ready: ");
  s.println(_model.attitudeReady(now) ? "YES" : "NO");

  s.print("Assisted mode blocked: ");
  s.println(accel.blocked ? "YES" : "NO");
}

void Cli::printResources(Stream::Printer& s) const
{
  const auto& state = _model.state;
  const auto& stats = state.stats;
  const auto& loop = state.loopTimer;

  s.println("Resource diagnostics");

  s.print("Free heap (bytes): ");
  s.println(Hal::Board::getFreeHeap());

  s.print("CPU load estimate (%): ");
  s.print(stats.getCpuLoad(), 2);
  s.println();

  s.print("PID target period (us): ");
  s.println(loop.interval);

  s.print("Last PID scheduler period (us): ");

  if (loop.iteration >= 2u)
  {
    s.println(loop.delta);
  }
  else
  {
    s.println("N/A");
  }

  s.print("Measured inner PID rate (Hz): ");
  s.print(stats.getFreq(COUNTER_INNER_PID), 1);
  s.println();

  s.print("Mean inner PID execution (us): ");

  if (stats.getFreq(COUNTER_INNER_PID) > 0.0f)
  {
    s.print(stats.getReal(COUNTER_INNER_PID), 2);
    s.println();
  }
  else
  {
    s.println("N/A");
  }

  s.print("Telemetry load (%): ");
  s.print(stats.getLoad(COUNTER_TELEMETRY), 2);
  s.println();

  s.print("Serial load (%): ");
  s.print(stats.getLoad(COUNTER_SERIAL), 2);
  s.println();
  s.print("GPS processing load (%): ");
  s.print(stats.getLoad(COUNTER_GPS_READ), 2);
  s.println();

  s.print("GPS processing frequency (Hz): ");
  s.print(stats.getFreq(COUNTER_GPS_READ), 1);
  s.println();

  s.print("Mean GPS processing (us): ");

  if (stats.getFreq(COUNTER_GPS_READ) > 0.0f)
  {
    s.print(stats.getReal(COUNTER_GPS_READ), 2);
    s.println();
  }
  else
  {
    s.println("N/A");
  }

  const auto& battery = state.battery;
  const uint32_t nowMs = millis();

  s.println();
  s.println("Battery diagnostics");

  s.print("Voltage source ADC: ");
  s.println(_model.config.vbat.source == VBAT_SOURCE_ADC ? "YES" : "NO");

  if (_model.config.vbat.source != VBAT_SOURCE_ADC ||
      !battery.diagnosticReady(nowMs))
  {
    s.println("Battery measurements: N/A");
    return;
  }

  s.print("Voltage sample age (ms): ");
  s.println(uint32_t(nowMs - battery.lastVoltageMs));

  s.print("Pack voltage (V): ");
  s.print(battery.voltage, 2);
  s.println();

  s.print("Estimated cell count: ");
  s.println(static_cast<int>(battery.cells));

  s.print("Estimated average cell voltage (V): ");
  s.print(battery.cellVoltage, 2);
  s.println();

  s.print("Estimated remaining (%): ");
  s.print(battery.percentage, 1);
  s.println();

  s.print("Low voltage warning: ");
  s.println(battery.warn(_model.config.vbat.cellWarning) ? "YES" : "NO");
}

void Cli::printStats(Stream::Printer& s) const
{
  s.print("    cpu freq: ");
  s.print(Hal::Board::getCpuFreq());
  s.println(" MHz");

  s.print("  gyro clock: ");
  s.print(_model.state.gyro.clock);
  s.println(" Hz");

  s.print("   gyro rate: ");
  s.print(_model.state.gyro.timer.rate);
  s.println(" Hz");

  s.print("   loop rate: ");
  s.print(_model.state.loopTimer.rate);
  s.println(" Hz");

  s.print("  mixer rate: ");
  s.print(_model.state.mixer.timer.rate);
  s.println(" Hz");

  s.print("  accel rate: ");
  s.print(_model.state.accel.timer.rate);
  s.println(" Hz");

  s.print("   baro rate: ");
  s.print(_model.state.baro.rate);
  s.println(" Hz");

  s.print("    mag rate: ");
  s.print(_model.state.mag.timer.rate);
  s.println(" Hz");
}

} // namespace Espfc::Connect
