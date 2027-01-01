#include "Control/Actuator.hpp"
#include "Rc/PilotCrsf.hpp"
#include "Device/Input/InputCRSF.hpp"
#include "Device/Input/InputIBUS.hpp"
#include "Device/Input/InputSBUS.hpp"
#include "Input.hpp"
#include "MockSerialStream.hpp"
#include "TelemetryManager.hpp"
#include "msp/msp_protocol.h"
#include <ArduinoFake.h>
#include <Gps.hpp>
#include <platform.h>
#include <unity.h>

using namespace Espfc;
using namespace Espfc::Device::Input;
using namespace Espfc::Rc;
using namespace fakeit;

void test_input_crsf_rc_valid()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0xDF, 0xD9, 0xC0, 0xF7, 0x8B, 0x5F, 0x94, 0xAF,
                          0x7C, 0xE5, 0x2B, 0x5F, 0xF9, 0xCA, 0x07, 0x00, 0x00, 0x4C, 0x7C, 0xE2, 0x23};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_UINT8(data[i], frame_data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x23, crc);
  TEST_ASSERT_EQUAL_UINT8(0x23, frame.crc());

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);

  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(1));
  TEST_ASSERT_EQUAL_UINT16(1425u, input.get(2));
  TEST_ASSERT_EQUAL_UINT16(1500u, input.get(3));
  TEST_ASSERT_EQUAL_UINT16(1000u, input.get(4));
  TEST_ASSERT_EQUAL_UINT16(1000u, input.get(5));
}

void test_input_crsf_rc_valid_no_payload()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x02, 0x16, 0xD3};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_UINT8(data[i], frame_data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0xD3, crc);
  TEST_ASSERT_EQUAL_UINT8(0xD3, frame.crc());

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x02, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);
}

void test_input_crsf_rc_prefix()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr, nullptr);

  // prefix with few random bytes
  const uint8_t data[] = {0xA1, 0x04, 0xC5, 0x09, 0xC8, 0x18, 0x16, 0xE0, 0x03, 0xDF, 0xD9, 0xC0, 0xF7, 0x8B, 0x5F,
                          0x94, 0xAF, 0x7C, 0xE5, 0x2B, 0x5F, 0xF9, 0xCA, 0x07, 0x00, 0x00, 0x4C, 0x7C, 0xE2, 0x23};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x23, crc);

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);

  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(1));
}

void test_crsf_encode_rc()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  const uint8_t expected[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0x2B, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F,
                              0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xDB};

  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  TEST_ASSERT_EQUAL_UINT8(expected[0], frame_data[0]); // addr
  TEST_ASSERT_EQUAL_UINT8(expected[1], frame_data[1]); // size
  TEST_ASSERT_EQUAL_UINT8(expected[2], frame_data[2]); // type
  TEST_ASSERT_EQUAL_UINT8(expected[3], frame_data[3]);
  TEST_ASSERT_EQUAL_UINT8(expected[4], frame_data[4]);
  TEST_ASSERT_EQUAL_UINT8(expected[5], frame_data[5]);
  TEST_ASSERT_EQUAL_UINT8(expected[6], frame_data[6]);
  TEST_ASSERT_EQUAL_UINT8(expected[7], frame_data[7]);
  TEST_ASSERT_EQUAL_UINT8(expected[8], frame_data[8]);
  TEST_ASSERT_EQUAL_UINT8(expected[9], frame_data[9]);
  TEST_ASSERT_EQUAL_UINT8(expected[10], frame_data[10]);
  TEST_ASSERT_EQUAL_UINT8(expected[11], frame_data[11]);
  TEST_ASSERT_EQUAL_UINT8(expected[12], frame_data[12]);
  TEST_ASSERT_EQUAL_UINT8(expected[13], frame_data[13]);
  TEST_ASSERT_EQUAL_UINT8(expected[14], frame_data[14]);
  TEST_ASSERT_EQUAL_UINT8(expected[15], frame_data[15]);
  TEST_ASSERT_EQUAL_UINT8(expected[16], frame_data[16]);
  TEST_ASSERT_EQUAL_UINT8(expected[17], frame_data[17]);
  TEST_ASSERT_EQUAL_UINT8(expected[18], frame_data[18]);
  TEST_ASSERT_EQUAL_UINT8(expected[19], frame_data[19]);
  TEST_ASSERT_EQUAL_UINT8(expected[20], frame_data[20]);
  TEST_ASSERT_EQUAL_UINT8(expected[21], frame_data[21]);
  TEST_ASSERT_EQUAL_UINT8(expected[22], frame_data[22]);
  TEST_ASSERT_EQUAL_UINT8(expected[23], frame_data[23]);
  TEST_ASSERT_EQUAL_UINT8(expected[24], frame_data[24]);
  TEST_ASSERT_EQUAL_UINT8(expected[25], frame_data[25]); // crc

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0xdb, crc);

  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x18, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, frame.type);
}

void test_crsf_decode_rc_struct()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  Crsf::decodeRcData(channels, (const CrsfData*)frame.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(988, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}

void test_crsf_decode_rc_shift8()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 172;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  Crsf::decodeRcDataShift8(channels, (const CrsfData*)frame.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(988, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}

/*void test_crsf_decode_rc_shift32()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  CrsfData data;
  data.chan0 = 992;
  data.chan1 = 992;
  data.chan2 = 191;
  data.chan3 = 992;
  data.chan4 = 992;
  data.chan5 = 992;
  data.chan6 = 992;
  data.chan7 = 992;
  data.chan8 = 992;
  data.chan9 = 992;
  data.chan10 = 992;
  data.chan11 = 992;
  data.chan12 = 992;
  data.chan13 = 992;
  data.chan14 = 992;
  data.chan15 = 992;

  Crsf::encodeRcData(frame, data);

  uint16_t channels[16] = { 0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0};

  Crsf::decodeRcDataShift32(channels, (const CrsfData*)frame.message.payload);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[1]);
  TEST_ASSERT_EQUAL_UINT16(1000, channels[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[3]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[4]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[5]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[6]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[7]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[11]);

  TEST_ASSERT_EQUAL_UINT16(1500, channels[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[13]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[14]);
  TEST_ASSERT_EQUAL_UINT16(1500, channels[15]);
}*/

void test_crsf_encode_tlm()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  frame.prepare(CRSF_FRAMETYPE_HEARTBEAT);
  frame.writeU8(0x01);
  frame.finalize();

  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.addr);       // addr
  TEST_ASSERT_EQUAL_UINT8(0x03, frame.size);       // size
  TEST_ASSERT_EQUAL_UINT8(0x0B, frame.type);       // type: heartbeat
  TEST_ASSERT_EQUAL_UINT8(0x01, frame.payload[0]); // payload
  TEST_ASSERT_EQUAL_UINT8(0x90, frame.payload[1]); // crc

  const uint8_t crc = Crsf::crc(frame);
  TEST_ASSERT_EQUAL_UINT8(0x90, crc);
}

void test_crsf_message_write_u16_u32_string()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  frame.prepare(CRSF_FRAMETYPE_DEVICE_INFO);
  frame.writeU16(0x1234);
  frame.writeU32(0xA1B2C3D4);
  frame.writeString("ab");
  frame.writeString("cd", true);

  const uint8_t expected[] = {0x34, 0x12, 0xD4, 0xC3, 0xB2, 0xA1, 'a', 'b', 'c', 'd', 0};
  TEST_ASSERT_EQUAL_UINT8(sizeof(expected) + 2, frame.size);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, frame.payload, sizeof(expected));
}

void test_crsf_encode_msp_v1()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  resp.writeU8(1);
  resp.writeU8(2);
  resp.writeU8(3);

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, true, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(10, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x30, frame.payload[2]); // status

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]); // type // api_version(1)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[5]); // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[6]); // param2
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[7]); // param3

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x6D, frame.crc());
}

void test_crsf_encode_msp_v1_fragmented()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  for (size_t i = 0; i < 64; i++)
  {
    resp.writeU8(i);
  }

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, true, beg, end);
  TEST_ASSERT_FALSE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(62, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x30, frame.payload[2]); // status

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(64, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]);  // type // api_version(1)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[5]); // param0
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[6]); // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[7]); // param2

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0xFE, frame.crc());

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, seq++, false, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(14, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC
  TEST_ASSERT_EQUAL_UINT8(0x21, frame.payload[2]); // status

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(55, frame.payload[3]); // param55
  TEST_ASSERT_EQUAL_UINT8(56, frame.payload[4]); // param56
  TEST_ASSERT_EQUAL_UINT8(57, frame.payload[5]); // param57

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x73, frame.crc());
}

void test_crsf_encode_msp_v2()
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  Connect::MspResponse resp;
  resp.version = Connect::MSP_V2;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  resp.writeU8(1);
  resp.writeU8(2);
  resp.writeU8(3);

  uint8_t buff[255];
  size_t size = resp.serialize(buff, sizeof(buff));
  const uint8_t* beg = buff + 3;        // skip msp header
  const uint8_t* end = buff + size - 1; // skip crc
  uint8_t seq = 0xff;

  beg = Crsf::encodeMspData(frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 2, seq, true, beg, end);
  TEST_ASSERT_TRUE(beg == end);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(13, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_RESP, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[0]); // radio-transmitter addr
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[1]); // FC addr
  TEST_ASSERT_EQUAL_UINT8(0x5F, frame.payload[2]); // status flags

  // ext msp v2 header
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[3]); // flags
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[4]); // type: api_version(1) (lo)
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[5]); // type: api_version(1) (hi)
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[6]); // size (lo)
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[7]); // size (hi)

  // ext msp payload
  TEST_ASSERT_EQUAL_UINT8(1, frame.payload[8]);  // param1
  TEST_ASSERT_EQUAL_UINT8(2, frame.payload[9]);  // param2
  TEST_ASSERT_EQUAL_UINT8(3, frame.payload[10]); // param3

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x10, frame.crc());
}

void test_crsf_decode_msp_v1()
{
  const uint8_t data[] = {0xc8, 0x08, 0x7a, 0xc8, 0xea, 0x32, 0x00, 0x70, 0x70, 0x4b};
  CrsfMessage frame;
  std::copy_n(data, sizeof(data), (uint8_t*)&frame);

  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame, m, origin);

  // crsf headers
  TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, frame.addr);
  TEST_ASSERT_EQUAL_UINT8(0x08, frame.size);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_MSP_REQ, frame.type);

  // crsf ext headers
  TEST_ASSERT_EQUAL_UINT8(0xC8, frame.payload[0]); // FC addr
  TEST_ASSERT_EQUAL_UINT8(0xEA, frame.payload[1]); // radio-transmitter addr (origin)
  TEST_ASSERT_EQUAL_UINT8(0x32, frame.payload[2]); // status flags

  // ext msp v1 header
  TEST_ASSERT_EQUAL_UINT8(0x00, frame.payload[3]); // size
  TEST_ASSERT_EQUAL_UINT8(0x70, frame.payload[4]); // type: msp_pid(0x70)

  // ext msp payload
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_EQUAL_UINT8(Connect::MSP_V1, m.version);
  TEST_ASSERT_EQUAL_UINT8(0, m.received);
  TEST_ASSERT_EQUAL_UINT8(0x70, m.cmd);

  // crsf crc
  TEST_ASSERT_EQUAL_UINT8(0x4B, frame.crc());

  // origin
  TEST_ASSERT_EQUAL_UINT8(0xEA, origin);
}

void test_csrf_decode_msp_v1_fragmented()
{
  // generate example msp message into buffer
  uint8_t buff[64] = {0};
  Connect::MspResponse resp;
  resp.version = Connect::MSP_V1;
  resp.cmd = MSP_API_VERSION;
  resp.result = 0;
  for (uint8_t i = 0; i < 32; i++)
  {
    resp.writeU8(i);
  }
  resp.serialize(buff, sizeof(buff));

  // we need only range from 3 to 37
  const size_t dataLen = 34;
  const uint8_t* dataPtr = buff + 3;                 // skip msp header ($M<)
  const uint8_t flags1 = (1 << 5) | (1 << 4) | 0x00; // v(1) + start(1) + sequence(0)
  const uint8_t flags2 = (1 << 5) | (0 << 4) | 0x01; // v(1) + start(0) + sequence(1)
  const uint8_t dst = CRSF_ADDRESS_FLIGHT_CONTROLLER;
  const uint8_t src = CRSF_ADDRESS_RADIO_TRANSMITTER;

  // create first fragmented frame
  CrsfMessage frame1;
  frame1.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame1.writeU8(dst);
  frame1.writeU8(src);
  frame1.writeU8(flags1);
  for (size_t i = 0; i < 17; i++)
  {
    frame1.writeU8(dataPtr[i]);
  }
  frame1.finalize();
  TEST_ASSERT_EQUAL_UINT8(22, frame1.size);

  // create second fragmented frame
  CrsfMessage frame2;
  frame2.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame2.writeU8(dst);
  frame2.writeU8(src);
  frame2.writeU8(flags2);
  for (size_t i = 17; i < dataLen; i++)
  {
    frame2.writeU8(dataPtr[i]);
  }
  frame2.finalize();
  TEST_ASSERT_EQUAL_UINT8(22, frame2.size);

  // decode first frame
  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame1, m, origin);

  TEST_ASSERT_FALSE(m.isReady()); // not ready until we get the rest of the data
  TEST_ASSERT_TRUE(m.isCmd());

  // decode second frame
  Crsf::decodeMsp(frame2, m, origin);

  // assert that we receied same message that is valid and complete
  TEST_ASSERT_TRUE(m.isReady());
  TEST_ASSERT_TRUE(m.isCmd());
  TEST_ASSERT_EQUAL_UINT8(Connect::MSP_V1, m.version);
  TEST_ASSERT_EQUAL_UINT8(MSP_API_VERSION, m.cmd);
  TEST_ASSERT_EQUAL_UINT8(32, m.received);
  TEST_ASSERT_EQUAL_UINT8(32, m.expected);

  for (uint8_t i = 0; i < 32; i++)
  {
    TEST_ASSERT_EQUAL_UINT8(i, m.buffer[i]);
  }

  TEST_ASSERT_EQUAL_UINT8(src, origin);
}

struct GuardedCrsfMessage
{
  CrsfMessage frame;
  uint8_t guard[4];
} __attribute__((__packed__));

static bool guardIntact(const GuardedCrsfMessage& m)
{
  for (size_t i = 0; i < sizeof(m.guard); i++)
  {
    if (m.guard[i] != 0xAA) return false;
  }
  return true;
}

void test_crsf_message_fits_max_frame()
{
  TEST_ASSERT_EQUAL(CRSF_FRAME_SIZE_MAX, sizeof(CrsfMessage));
  TEST_ASSERT_EQUAL(57, CRSF_MSP_CHUNK_SIZE_MAX);
}

void test_input_crsf_parse_max_frame()
{
  CrsfMessage src;
  src.prepare(CRSF_FRAMETYPE_MSP_REQ);
  src.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  src.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  src.writeU8((1 << 5) | (1 << 4));
  for (size_t i = 0; i < CRSF_MSP_CHUNK_SIZE_MAX; i++)
  {
    src.writeU8(i);
  }
  src.finalize();
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAME_SIZE_MAX - 2, src.size);

  InputCRSF input;
  GuardedCrsfMessage dst;
  memset(&dst, 0xAA, sizeof(dst));

  When(Method(ArduinoFake(), micros)).Return(0);
  input.begin(nullptr, nullptr);

  const uint8_t* data = reinterpret_cast<const uint8_t*>(&src);
  for (size_t i = 0; i < src.size + 2u; i++)
  {
    input.parse(dst.frame, data[i]);
  }

  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_UINT8(src.size, dst.frame.size);
  TEST_ASSERT_EQUAL_UINT8(src.crc(), dst.frame.crc());
  TEST_ASSERT_EQUAL_UINT8(src.crc(), dst.frame.payload[dst.frame.size - 2]);
}

void test_crsf_encode_msp_max_chunk()
{
  GuardedCrsfMessage dst;
  memset(&dst, 0xAA, sizeof(dst));

  uint8_t data[100];
  for (size_t i = 0; i < sizeof(data); i++)
  {
    data[i] = i;
  }
  const uint8_t* end = data + sizeof(data);

  const uint8_t* next = Crsf::encodeMspData(dst.frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, 0, true, data, end);

  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_PTR(data + CRSF_MSP_CHUNK_SIZE_MAX, next);
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAME_SIZE_MAX - 2, dst.frame.size);
  TEST_ASSERT_EQUAL_UINT8(dst.frame.crc(), dst.frame.payload[dst.frame.size - 2]);

  // invalid range must not produce negative length
  next = Crsf::encodeMspData(dst.frame, CRSF_ADDRESS_RADIO_TRANSMITTER, 1, 0, true, end, data);
  TEST_ASSERT_TRUE(guardIntact(dst));
  TEST_ASSERT_EQUAL_PTR(end, next);
  TEST_ASSERT_EQUAL_UINT8(5, dst.frame.size);
}

static CrsfMessage makeMspFrame(uint8_t status, const uint8_t* data, size_t len)
{
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  frame.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  frame.writeU8(status);
  frame.write(data, len);
  frame.finalize();
  return frame;
}

void test_crsf_decode_msp_too_short_frame()
{
  Connect::MspMessage m;
  uint8_t origin = 0;

  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));
  frame.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame.finalize();

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

void test_crsf_decode_msp_v1_truncated_header()
{
  // header claims 255 bytes, but frame has no room for msp header
  const uint8_t data[] = {0xff};
  CrsfMessage frame = makeMspFrame((1 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_v2_truncated_header()
{
  // v2 header: flags, cmd(lo, hi), size(lo, hi) = 0xffff, truncated
  const uint8_t data[] = {0x00, 0x70, 0x00};
  CrsfMessage frame = makeMspFrame((2 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_v2_size_too_large()
{
  const uint8_t data[] = {0x00, 0x70, 0x00, 0xff, 0xff, 1, 2, 3};
  CrsfMessage frame = makeMspFrame((2 << 5) | (1 << 4), data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
  TEST_ASSERT_EQUAL_UINT16(0, m.expected);
}

void test_crsf_decode_msp_continuation_too_short_frame()
{
  // v1 header: size=32, cmd=1, then first 10 bytes of payload
  uint8_t data[12] = {32, MSP_API_VERSION};
  CrsfMessage frame1 = makeMspFrame((1 << 5) | (1 << 4) | 0x00, data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  Crsf::decodeMsp(frame1, m, origin);
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(10, m.received);
  TEST_ASSERT_EQUAL_UINT16(32, m.expected);

  // continuation frame without room for status byte and data
  CrsfMessage frame2;
  memset(&frame2, 0, sizeof(frame2));
  frame2.prepare(CRSF_FRAMETYPE_MSP_REQ);
  frame2.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame2.writeU8(CRSF_ADDRESS_RADIO_TRANSMITTER);
  frame2.finalize();
  frame2.payload[2] = (1 << 5) | 0x01; // status in place of crc, sequence matches

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame2, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

void test_crsf_decode_msp_continuation_after_complete()
{
  const uint8_t data[] = {0, MSP_API_VERSION};
  CrsfMessage frame1 = makeMspFrame((1 << 5) | (1 << 4) | 0x00, data, sizeof(data));

  Connect::MspMessage m;
  uint8_t origin = 0;

  TEST_ASSERT_EQUAL_INT(1, Crsf::decodeMsp(frame1, m, origin));

  const uint8_t extra[] = {1, 2, 3};
  CrsfMessage frame2 = makeMspFrame((1 << 5) | 0x01, extra, sizeof(extra));

  TEST_ASSERT_EQUAL_INT(0, Crsf::decodeMsp(frame2, m, origin));
  TEST_ASSERT_FALSE(m.isReady());
  TEST_ASSERT_EQUAL_UINT16(0, m.received);
}

#if defined(ESPFC_RX_INA219_DISPLAY)

static CrsfMessage makeRxVoltageFrame(
    uint32_t session,
    uint32_t sequence,
    uint16_t millivolts,
    uint8_t status = 0,
    uint16_t ageMs = 0)
{
  CrsfMessage frame{};

  frame.prepare(CRSF_FRAMETYPE_ESPFC_RX_VOLTAGE);

  frame.writeU8(CRSF_ADDRESS_FLIGHT_CONTROLLER);
  frame.writeU8(CRSF_ADDRESS_CRSF_RECEIVER);

  frame.writeU8(0x49);
  frame.writeU8(0x4E);
  frame.writeU8(0x01);
  frame.writeU8(status);

  frame.writeU8(uint8_t(session >> 24));
  frame.writeU8(uint8_t(session >> 16));
  frame.writeU8(uint8_t(session >> 8));
  frame.writeU8(uint8_t(session));

  frame.writeU8(uint8_t(sequence >> 24));
  frame.writeU8(uint8_t(sequence >> 16));
  frame.writeU8(uint8_t(sequence >> 8));
  frame.writeU8(uint8_t(sequence));

  frame.writeU8(uint8_t(ageMs >> 8));
  frame.writeU8(uint8_t(ageMs));

  frame.writeU8(uint8_t(millivolts >> 8));
  frame.writeU8(uint8_t(millivolts));

  frame.finalize();

  return frame;
}

static void receiveRxVoltageFrame(
    InputCRSF& input,
    MockSerialStream& serial,
    const CrsfMessage& frame)
{
  const auto* bytes =
      reinterpret_cast<const uint8_t*>(&frame);

  serial.rx.insert(
      serial.rx.end(),
      bytes,
      bytes + frame.size + 2);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
}

void test_crsf_rx_voltage_known_frame()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  const uint8_t data[] = {
      0xC8, 0x14, 0x6F, 0xC8, 0xEC,
      0x49, 0x4E, 0x01, 0x00,
      0x00, 0x00, 0x00, 0x01,
      0x00, 0x00, 0x00, 0x01,
      0x00, 0x00, 0x30, 0xC0, 0xE7
  };

  serial.rx.insert(
      serial.rx.end(),
      data,
      data + sizeof(data));

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());

  TEST_ASSERT_EQUAL_UINT16(
      12480, display.millivolts(1000u));

  TEST_ASSERT_EQUAL_UINT16(0, input.get(2));

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(2000u));
}

void test_crsf_rx_voltage_duplicate_timeout()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  const auto frame =
      makeRxVoltageFrame(1u, 10u, 12480u);

  receiveRxVoltageFrame(input, serial, frame);

  When(Method(ArduinoFake(), millis)).AlwaysReturn(1900u);

  receiveRxVoltageFrame(input, serial, frame);

  TEST_ASSERT_EQUAL_UINT16(
      12480, display.millivolts(1999u));

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(2000u));
}

void test_crsf_rx_voltage_sensor_errors()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 1u, 12480u));

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 2u, 0u, 1u));

  TEST_ASSERT_TRUE(
      display.status(1000u) ==
      Utils::RxVoltageDisplay::Status::SENSOR_ERROR);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 3u, 26001u));

  TEST_ASSERT_TRUE(
      display.status(1000u) ==
      Utils::RxVoltageDisplay::Status::INVALID);

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 4u, 12480u, 0u, 1000u));

  TEST_ASSERT_TRUE(
      display.status(1000u) ==
      Utils::RxVoltageDisplay::Status::STALE);

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 5u, 12340u));

  TEST_ASSERT_EQUAL_UINT16(
      12340, display.millivolts(1000u));
}

void test_crsf_rx_voltage_crc_and_address()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  auto frame = makeRxVoltageFrame(1u, 1u, 12480u);

  frame.writeCRC(frame.crc() ^ 0x01u);

  receiveRxVoltageFrame(input, serial, frame);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));

  frame = makeRxVoltageFrame(1u, 2u, 12480u);

  frame.payload[0] = CRSF_ADDRESS_RADIO_TRANSMITTER;
  frame.finalize();

  receiveRxVoltageFrame(input, serial, frame);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));

  frame = makeRxVoltageFrame(1u, 3u, 12480u);

  frame.payload[1] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
  frame.finalize();

  receiveRxVoltageFrame(input, serial, frame);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));

  frame = makeRxVoltageFrame(1u, 4u, 12480u);

  frame.size--;
  frame.finalize();

  receiveRxVoltageFrame(input, serial, frame);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));
}

void test_crsf_rx_voltage_sequence_and_restart()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(5u, 20u, 12480u));

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(5u, 19u, 11000u));

  TEST_ASSERT_EQUAL_UINT16(
      12480, display.millivolts(1000u));

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(6u, 1u, 12340u));

  TEST_ASSERT_EQUAL_UINT16(
      12340, display.millivolts(1000u));

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(5u, 21u, 11000u));

  TEST_ASSERT_EQUAL_UINT16(
      12340, display.millivolts(1000u));

  input.begin(&serial, nullptr, &display);

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1000u));
}

void test_crsf_rx_voltage_measurement_age()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0u);
  When(Method(ArduinoFake(), millis)).AlwaysReturn(1000u);

  Utils::RxVoltageDisplay display;
  MockSerialStream serial;
  InputCRSF input;

  input.begin(&serial, nullptr, &display);

  receiveRxVoltageFrame(
      input, serial,
      makeRxVoltageFrame(1u, 1u, 12480u, 0u, 400u));

  TEST_ASSERT_EQUAL_UINT16(
      12480, display.millivolts(1599u));

  TEST_ASSERT_EQUAL_UINT16(
      0, display.millivolts(1600u));
}

#endif
void test_input_crsf_rc_short_frame_ignored()
{
  InputCRSF input;
  CrsfMessage frame;
  memset(&frame, 0, sizeof(frame));

  When(Method(ArduinoFake(), micros)).Return(0);
  input.begin(nullptr, nullptr);

  const uint8_t data[] = {0xC8, 0x02, 0x16, 0xD3};
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  TEST_ASSERT_EQUAL_UINT16(0, input.get(0));
}

void test_input_crsf_bad_crc_preserves_throttle_and_recovers()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);
  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  auto receive = [&](const CrsfMessage& frame) {
    const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
    serial.rx.insert(serial.rx.end(), bytes, bytes + frame.size + 2);
    return input.update();
  };

  CrsfData channels{};
  CrsfMessage frame{};
  channels.chan2 = 172;
  Crsf::encodeRcData(frame, channels);
  TEST_ASSERT_EQUAL(INPUT_RECEIVED, receive(frame));
  TEST_ASSERT_EQUAL_UINT16(988, input.get(2));

  channels.chan2 = 992;
  Crsf::encodeRcData(frame, channels);
  CrsfMessage corrupted = frame;
  corrupted.writeCRC(frame.crc() ^ 0x01);
  TEST_ASSERT_EQUAL(INPUT_IDLE, receive(corrupted));
  TEST_ASSERT_EQUAL_UINT16(988, input.get(2));

  TEST_ASSERT_EQUAL(INPUT_RECEIVED, receive(frame));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(2));
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
}

void test_input_crsf_reinitialization_clears_parser_state()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfData channels{};
  channels.chan0 = 992;
  channels.chan1 = 992;
  channels.chan2 = 172;
  channels.chan3 = 992;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, channels);

  const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
  const size_t length = frame.size + 2;

  // Leave the parser midway through a frame.
  serial.rx.insert(serial.rx.end(), bytes, bytes + 8);
  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());

  // Reinitialize before the incomplete frame finishes.
  input.begin(&serial, nullptr);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_EQUAL_UINT16(0, input.get(2));

  // The first complete frame must be accepted.
  serial.rx.insert(serial.rx.end(), bytes, bytes + length);
  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(988, input.get(2));

  // Leave a decoded command pending before reinitialization.
  CrsfMessage pending{};
  for (size_t i = 0; i < length; i++)
  {
    input.parse(pending, bytes[i]);
  }

  input.begin(&serial, nullptr);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_EQUAL_UINT16(0, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(0, input.get(2));

  // Verify normal reception resumes.
  serial.rx.insert(serial.rx.end(), bytes, bytes + length);
  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL_UINT16(988, input.get(2));
}

void test_input_ibus_rc_valid()
{
  InputIBUS input;
  InputIBUS::IBusData frame;
  memset(&frame, 0, sizeof(frame));
  uint8_t* frame_data = reinterpret_cast<uint8_t*>(&frame);

  When(Method(ArduinoFake(), micros)).Return(0);

  input.begin(nullptr);

  // const uint8_t data[] = {
  //   0x20, 0x40,  // preambule (len, cmd)
  //   0xDC, 0x05,  0xDC, 0x05,  0xBE, 0x05,  0xDC, 0x05, // channel 1-4
  //   0xD0, 0x07,  0xD0, 0x07,  0xDC, 0x05,  0xDC, 0x05, // channel 5-8
  //   0xDC, 0x05,  0xDC, 0x05,  0xDC, 0x05,  0xDC, 0x05, // channel 9-12
  //   0xDC, 0x05,  0xDC, 0x05,  // channel 13-14
  //   0x83, 0xF3  // checksum
  // };

  const uint8_t data[] = {
      0x20, 0x40, 0xDB, 0x05, 0xDC, 0x05, 0x54, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xD0, 0x07, 0xD2, 0x05,
      0xE8, 0x03, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDA, 0xF3,
  };
  for (size_t i = 0; i < sizeof(data); i++)
  {
    input.parse(frame, data[i]);
  }

  for (size_t i = 0; i < sizeof(data); i++)
  {
    TEST_ASSERT_EQUAL_HEX8(data[i], frame_data[i]);
  }

  TEST_ASSERT_EQUAL_HEX16(0xF3DA, frame.checksum);

  TEST_ASSERT_EQUAL_HEX8(0x20, frame.len);
  TEST_ASSERT_EQUAL_HEX8(0x40, frame.cmd);

  TEST_ASSERT_EQUAL_UINT16(1499, frame.ch[0]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[1]);
  TEST_ASSERT_EQUAL_UINT16(1364, frame.ch[2]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[3]);
  TEST_ASSERT_EQUAL_UINT16(1000, frame.ch[4]);
  TEST_ASSERT_EQUAL_UINT16(2000, frame.ch[5]);
  TEST_ASSERT_EQUAL_UINT16(1490, frame.ch[6]);
  TEST_ASSERT_EQUAL_UINT16(1000, frame.ch[7]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[8]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[9]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[10]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[11]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[12]);
  TEST_ASSERT_EQUAL_UINT16(1500, frame.ch[13]);

  TEST_ASSERT_EQUAL_UINT16(1499, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(1));
  TEST_ASSERT_EQUAL_UINT16(1364, input.get(2));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(3));
  TEST_ASSERT_EQUAL_UINT16(1000, input.get(4));
  TEST_ASSERT_EQUAL_UINT16(2000, input.get(5));
  TEST_ASSERT_EQUAL_UINT16(1490, input.get(6));
  TEST_ASSERT_EQUAL_UINT16(1000, input.get(7));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(8));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(9));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(10));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(11));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(12));
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(13));
}

void test_input_frame_rate_zero_delta()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(5000);
  Model model;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);
  model.state.input.frameTime = 5000;
  model.state.input.frameDelta = 0;

  input.updateFrameRate();

  TEST_ASSERT_EQUAL_UINT32(1, model.state.input.frameDelta);
  TEST_ASSERT_EQUAL_UINT32(1000000, model.state.input.frameRate);
}

static void pushSbusFrame(MockSerialStream& serial, uint16_t rawVal, uint8_t flags)
{
  SbusData frame;
  memset(&frame, 0, sizeof(frame));
  frame.syncByte = 0x0F;
  frame.chan0 = rawVal;
  frame.chan1 = rawVal;
  frame.chan2 = rawVal;
  frame.chan3 = rawVal;
  frame.chan4 = rawVal;
  frame.chan5 = rawVal;
  frame.chan6 = rawVal;
  frame.chan7 = rawVal;
  frame.chan8 = rawVal;
  frame.chan9 = rawVal;
  frame.chan10 = rawVal;
  frame.chan11 = rawVal;
  frame.chan12 = rawVal;
  frame.chan13 = rawVal;
  frame.chan14 = rawVal;
  frame.chan15 = rawVal;
  frame.flags = flags;
  frame.endByte = 0x00;

  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&frame);
  for (size_t i = 0; i < sizeof(frame); i++)
  {
    serial.rx.push_back(bytes[i]);
  }
}

static void setupSerialInput(Model& model, MockSerialStream& serial, Input& input, SerialRXProvider provider)
{
  model.config.featureMask |= Espfc::FEATURE_RX_SERIAL;
  model.config.input.serialRxProvider = provider;
  model.config.serial[SERIAL_UART_0].functionMask = SERIAL_FUNCTION_RX_SERIAL;
  model.state.serial[SERIAL_UART_0].stream = &serial;
  model.state.input.timer.rate = 500;
  model.state.loopTimer.rate = 500;
  input.begin();
}

void test_input_crsf_link_stats_do_not_refresh_commands()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);
  model.config.failsafe.delay = 4;
  setupSerialInput(model, serial, input, SERIALRX_CRSF);
  model.updateModes(1 << MODE_ARMED);

  uint32_t now = 0;
  auto receive = [&](const CrsfMessage& frame) {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
    serial.rx.insert(serial.rx.end(), bytes, bytes + frame.size + 2);
    input.update();
  };

  CrsfData channels{};
  channels.chan0 = channels.chan1 = channels.chan3 = 992;
  channels.chan2 = 172;
  CrsfMessage rc{};
  Crsf::encodeRcData(rc, channels);
  for (int i = 0; i < 6; i++) receive(rc);
  const uint32_t lastCommand = now;
  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  CrsfMessage stats{};
  stats.prepare(CRSF_FRAMETYPE_LINK_STATISTICS);
  for (size_t i = 0; i < sizeof(CrsfLinkStats); i++) stats.writeU8(0);
  stats.finalize();

  // The UART stays busy while pilot commands stop.
  for (int i = 0; i < 19; i++) receive(stats);
  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  receive(stats);
  TEST_ASSERT_EQUAL_UINT32(200000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  for (int i = 0; i < 21; i++) receive(stats);
  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(410000, model.state.input.lossTime);
  TEST_ASSERT_TRUE(model.state.input.rxFailSafe);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));

  receive(rc);
  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
}

void test_input_crsf_silence_across_timer_rollover()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 4;
  setupSerialInput(model, serial, input, SERIALRX_CRSF);
  model.updateModes(1 << MODE_ARMED);

  // Start 160 ms before the 32-bit microsecond timer wraps.
  uint32_t now = 0u - 160000u;
  model.state.input.frameTime = now;

  CrsfData channels{};
  channels.chan0 = 992;
  channels.chan1 = 992;
  channels.chan2 = 172;
  channels.chan3 = 992;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, channels);

  const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
  const size_t length = frame.size + 2;

  auto advanceTime = [&](uint32_t elapsed) {
    now += elapsed;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  };

  // Establish six valid commands at 100 Hz.
  for (int i = 0; i < 6; i++)
  {
    advanceTime(10000);
    serial.rx.insert(serial.rx.end(), bytes, bytes + length);
    input.update();
  }

  const uint32_t lastCommand = now;

  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Stop all UART traffic and cross the timer rollover.
  advanceTime(100000);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(0, now);
  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(100000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // One microsecond before stage 1.
  advanceTime(99999);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(199999, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Stage 1 starts at exactly 200 ms.
  advanceTime(1);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(200000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Stage 2 currently uses a strict greater-than comparison.
  advanceTime(200000);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(400000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // The first microsecond beyond the configured timeout.
  advanceTime(1);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(400001, model.state.input.lossTime);
  TEST_ASSERT_EQUAL_UINT32(lastCommand, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_LANDED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_TRUE(model.state.input.rxFailSafe);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_EQUAL(DISARM_REASON_FAILSAFE, model.state.mode.disarmReason);

  // Restore valid commands after the failsafe disarm.
  for (int i = 0; i < 6; i++)
  {
    advanceTime(10000);
    serial.rx.insert(serial.rx.end(), bytes, bytes + length);
    input.update();
  }

  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(0, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
}

void test_pilot_crsf_existing_decoder()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  setupSerialInput(model, serial, input, SERIALRX_CRSF);

  PilotLink::Controls controls{};

  controls.roll = 2000;
  controls.pitch = 1000;
  controls.throttle = 1250;
  controls.yaw = 1500;
  controls.flags = PilotLink::ANGLE;

  const auto frame = PilotLink::makeCrsfFrame(controls);

  for (uint32_t i = 1; i <= 6; ++i)
  {
    When(Method(ArduinoFake(), micros)).AlwaysReturn(i * 10000);

    serial.rx.insert(serial.rx.end(), frame.begin(), frame.end());

    input.update();
  }

  TEST_ASSERT_TRUE(model.state.input.channelsValid);
  TEST_ASSERT_EQUAL_UINT32(60000, model.state.input.signalTime);

  TEST_ASSERT_INT_WITHIN(
      2, 2000, model.state.input.raw[AXIS_ROLL]);

  TEST_ASSERT_INT_WITHIN(
      2, 1000, model.state.input.raw[AXIS_PITCH]);

  TEST_ASSERT_INT_WITHIN(
      2, 1250, model.state.input.raw[AXIS_THRUST]);

  TEST_ASSERT_INT_WITHIN(
      2, 1500, model.state.input.raw[AXIS_YAW]);
}

void test_invalid_crsf_does_not_refresh_signal()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 4;

  setupSerialInput(model, serial, input, SERIALRX_CRSF);

  PilotLink::Controls controls{};
  const auto good = PilotLink::makeCrsfFrame(controls);

  for (uint32_t i = 1; i <= 6; ++i)
  {
    When(Method(ArduinoFake(), micros)).AlwaysReturn(i * 10000);

    serial.rx.insert(serial.rx.end(), good.begin(), good.end());

    input.update();
  }

  const uint32_t lastValid = model.state.input.signalTime;
  const uint32_t count = model.state.input.frameCount;

  CrsfData invalid{};

  invalid.chan0 = 0;
  invalid.chan1 = 992;
  invalid.chan2 = 192;
  invalid.chan3 = 992;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, invalid);

  const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);

  for (uint32_t i = 1; i <= 21; ++i)
  {
    When(Method(ArduinoFake(), micros))
        .AlwaysReturn(lastValid + i * 10000);

    serial.rx.insert(
        serial.rx.end(),
        bytes,
        bytes + frame.size + 2);

    input.update();
  }

  TEST_ASSERT_FALSE(model.state.input.channelsValid);
  TEST_ASSERT_EQUAL_UINT32(lastValid, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(count, model.state.input.frameCount);

  TEST_ASSERT_EQUAL(
      FC_FAILSAFE_RX_LOSS_DETECTED,
      model.state.failsafe.phase);
}

void test_crsf_requires_arm_release_after_failsafe()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);
  Control::Actuator actuator(model);

  model.config.failsafe.delay = 4;

  setupSerialInput(model, serial, input, SERIALRX_CRSF);

  for (auto& condition : model.config.conditions)
  {
    condition.min = 900;
    condition.max = 900;
  }

  auto& arm = model.config.conditions[0];

  arm.id = MODE_ARMED;
  arm.ch = AXIS_AUX_1;
  arm.min = 1300;
  arm.max = 2100;

  PilotLink::Controls controls{};

  uint32_t now = 0;

  auto receive = [&]() {
    now += 10000;

    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);

    const auto frame = PilotLink::makeCrsfFrame(controls);

    serial.rx.insert(serial.rx.end(), frame.begin(), frame.end());

    input.update();
    actuator.updateModeMask();
  };

  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);

  controls.flags = PilotLink::ARM;

  for (int i = 0; i < 6; ++i) receive();

  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));

  controls.flags = 0;
  receive();

  TEST_ASSERT_FALSE(model.state.input.armReleaseRequired);

  model.state.input.raw[AXIS_AUX_1] = 2500;
  model.state.input.us[AXIS_AUX_1] = 1800;

  actuator.updateModeMask();

  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));

  controls.flags = PilotLink::ARM;
  receive();

  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));

  controls.flags = 0;
  receive();

  TEST_ASSERT_FALSE(model.state.input.armReleaseRequired);

  model.updateModes(1u << MODE_ARMED);

  now += 410000;

  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);

  input.update();

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);

  TEST_ASSERT_EQUAL_UINT32(
      DISARM_REASON_FAILSAFE,
      model.state.mode.disarmReason);

  TEST_ASSERT_EQUAL(
      FC_FAILSAFE_LANDED,
      model.state.failsafe.phase);

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_ALTHOLD));

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_HEADING_HOLD));

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_POSITION_HOLD));

  TEST_ASSERT_FALSE(
      model.altitudeReady(now));

  TEST_ASSERT_FALSE(
      model.headingReady(now));

  TEST_ASSERT_FALSE(
      model.state.mode.headingCaptured);

  TEST_ASSERT_EQUAL_FLOAT(
      0.0f,
      model.state.altitude.blend);

  controls.flags = PilotLink::ARM;

  for (int i = 0; i < 6; ++i) receive();

  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_TRUE(model.state.input.armReleaseRequired);

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_ALTHOLD));

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_POSITION_HOLD));

  TEST_ASSERT_FALSE(
      model.isModeActive(MODE_HEADING_HOLD));

  TEST_ASSERT_FALSE(
      model.altitudeReady(now));

  controls.flags = 0;
  receive();

  TEST_ASSERT_FALSE(model.state.input.armReleaseRequired);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
}

void test_input_sbus_signal_loss_triggers_failsafe()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 4; // 400 ms stage 2 timeout
  setupSerialInput(model, serial, input, SERIALRX_SBUS);
  model.updateModes(1 << MODE_ARMED);

  // Send valid SBUS frames every 10 ms to settle frameCount >= 5 and signalTime
  uint32_t now = 0;
  for (int i = 0; i < 6; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, 0);
    input.update();
  }

  const uint32_t lastValidTime = now;
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Keep sending SBUS SIGNAL_LOSS frames every 10 ms up to 190 ms (before stage 1 at 200 ms)
  for (int i = 0; i < 19; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(190000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Next lost frame reaches 200 ms -> stage 1
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
  input.update();

  TEST_ASSERT_EQUAL_UINT32(200000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_TRUE(model.isModeActive(MODE_ARMED));

  // Continue lost frames past 400 ms stage 2 timeout (410 ms) -> stage 2 & disarm
  for (int i = 0; i < 21; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(lastValidTime, model.state.input.signalTime);
  TEST_ASSERT_EQUAL_UINT32(410000, model.state.input.lossTime);
  TEST_ASSERT_EQUAL(FC_FAILSAFE_LANDED, model.state.failsafe.phase);
  TEST_ASSERT_TRUE(model.state.input.rxLoss);
  TEST_ASSERT_TRUE(model.state.input.rxFailSafe);
  TEST_ASSERT_FALSE(model.isModeActive(MODE_ARMED));
  TEST_ASSERT_EQUAL(DISARM_REASON_FAILSAFE, model.state.mode.disarmReason);
}

void test_input_sbus_signal_loss_keeps_last_channels()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  setupSerialInput(model, serial, input, SERIALRX_SBUS);

  // Send 6 valid frames with rawVal=1312 -> convert(1312) = 1700 us
  uint32_t now = 0;
  for (int i = 0; i < 6; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 1312, 0);
    input.update();
  }

  const int16_t expectedRoll = 1700 - model.config.input.deadband;
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.raw[0]);
  TEST_ASSERT_EQUAL_INT16(expectedRoll, model.state.input.buffer[0]);
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.buffer[AXIS_THRUST]);

  // Send a SIGNAL_LOSS frame carrying different channel values (rawVal=192 -> 1000 us)
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 192, SBUS_FLAG_SIGNAL_LOSS);
  input.update();

  // Last valid channel values must be preserved
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.raw[0]);
  TEST_ASSERT_EQUAL_INT16(expectedRoll, model.state.input.buffer[0]);
  TEST_ASSERT_EQUAL_INT16(1700, model.state.input.buffer[AXIS_THRUST]);
}

void test_input_sbus_signal_loss_keeps_frame_rate_and_recovers()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  Input input(model, telemetry);

  model.config.failsafe.delay = 5; // 500 ms
  setupSerialInput(model, serial, input, SERIALRX_SBUS);

  // Converge frameDelta to 10000 us (100 Hz)
  uint32_t now = 0;
  for (int i = 0; i < 40; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, 0);
    input.update();
  }

  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);

  // Send 25 SIGNAL_LOSS frames at 10 ms intervals (250 ms -> enters stage 1)
  for (int i = 0; i < 25; i++)
  {
    now += 10000;
    When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
    pushSbusFrame(serial, 992, SBUS_FLAG_SIGNAL_LOSS);
    input.update();
  }

  TEST_ASSERT_EQUAL(FC_FAILSAFE_RX_LOSS_DETECTED, model.state.failsafe.phase);
  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);

  // Recover with a valid frame 10 ms later
  now += 10000;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);
  pushSbusFrame(serial, 992, 0);
  input.update();

  TEST_ASSERT_EQUAL(FC_FAILSAFE_IDLE, model.state.failsafe.phase);
  TEST_ASSERT_EQUAL_UINT32(0, model.state.input.lossTime);
  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.frameTime);
  TEST_ASSERT_EQUAL_UINT32(now, model.state.input.signalTime);
  TEST_ASSERT_FALSE(model.state.input.rxLoss);
  TEST_ASSERT_FALSE(model.state.input.rxFailSafe);
  TEST_ASSERT_UINT32_WITHIN(200, 10000, model.state.input.frameDelta);
}

static void queueCrsfFrame(MockSerialStream& serial, const CrsfMessage& frame)
{
  const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);
  serial.rx.insert(serial.rx.end(), bytes, bytes + frame.size + 2);
}

static uint16_t readCrsfU16(const uint8_t* data)
{
  return static_cast<uint16_t>((uint16_t(data[0]) << 8) | data[1]);
}

void test_crsf_telemetry_timer_rollover()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);

  uint32_t now = 0u - 10000u;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);

  Model model;
  MockSerialStream serial;
  TelemetryManager telemetry(model);
  InputCRSF input;

  model.state.attitude.euler.x = 0.0f;
  model.state.attitude.euler.y = 0.0f;
  model.state.attitude.euler.z = 0.0f;

  input.begin(&serial, &telemetry);

  now += 19999u;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_EQUAL_UINT32(0, serial.data.size());

  now += 1u;
  When(Method(ArduinoFake(), micros)).AlwaysReturn(now);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_EQUAL_UINT32(10, serial.data.size());
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_ATTITUDE, serial.data[2]);

  input.update();

  TEST_ASSERT_EQUAL_UINT32(10, serial.data.size());
}

void test_crsf_partial_frame_timeout()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfData channels{};
  channels.chan0 = 992;
  channels.chan2 = 172;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, channels);

  const auto* bytes = reinterpret_cast<const uint8_t*>(&frame);

  serial.rx.insert(serial.rx.end(), bytes, bytes + 8);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());

  When(Method(ArduinoFake(), micros)).AlwaysReturn(10001);

  queueCrsfFrame(serial, frame);

  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(988, input.get(2));
}

void test_crsf_repeated_sync_recovery()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfData channels{};
  channels.chan0 = 992;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, channels);

  serial.rx.push_back(CRSF_SYNC_BYTE);
  queueCrsfFrame(serial, frame);

  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());
  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
}

void test_crsf_channel_bounds()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfData channels{};
  channels.chan0 = 992;
  channels.chan15 = 172;

  CrsfMessage frame{};
  Crsf::encodeRcData(frame, channels);

  queueCrsfFrame(serial, frame);

  TEST_ASSERT_EQUAL(INPUT_RECEIVED, input.update());

  TEST_ASSERT_EQUAL_UINT16(1500, input.get(0));
  TEST_ASSERT_EQUAL_UINT16(988, input.get(15));
  TEST_ASSERT_EQUAL_UINT16(0, input.get(16));
  TEST_ASSERT_EQUAL_UINT16(0, input.get(255));

  uint16_t output[18] = {};
  output[16] = 1234;
  output[17] = 5678;

  input.get(output, 18);

  TEST_ASSERT_EQUAL_UINT16(1500, output[0]);
  TEST_ASSERT_EQUAL_UINT16(988, output[15]);
  TEST_ASSERT_EQUAL_UINT16(1234, output[16]);
  TEST_ASSERT_EQUAL_UINT16(5678, output[17]);

  input.get(nullptr, 16);
}

void test_crsf_link_statistics_validity()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(1000);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfLinkStats stats{};

  TEST_ASSERT_FALSE(input.getLinkStats(stats, 1000));

  CrsfMessage frame{};
  frame.prepare(CRSF_FRAMETYPE_LINK_STATISTICS);

  frame.writeU8(75);
  frame.writeU8(80);
  frame.writeU8(98);
  frame.writeU8(static_cast<uint8_t>(-5));
  frame.writeU8(0);
  frame.writeU8(1);
  frame.writeU8(3);
  frame.writeU8(85);
  frame.writeU8(95);
  frame.writeU8(7);

  frame.finalize();

  queueCrsfFrame(serial, frame);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());
  TEST_ASSERT_TRUE(input.getLinkStats(stats, 1000));

  TEST_ASSERT_EQUAL_UINT8(75, stats.uplink_RSSI_1);
  TEST_ASSERT_EQUAL_UINT8(80, stats.uplink_RSSI_2);
  TEST_ASSERT_EQUAL_UINT8(98, stats.uplink_Link_quality);
  TEST_ASSERT_EQUAL_INT8(-5, stats.uplink_SNR);
  TEST_ASSERT_EQUAL_UINT8(95, stats.downlink_Link_quality);
  TEST_ASSERT_EQUAL_INT8(7, stats.downlink_SNR);

  TEST_ASSERT_TRUE(input.getLinkStats(stats, 1000999));
  TEST_ASSERT_FALSE(input.getLinkStats(stats, 1001000));

  TEST_ASSERT_EQUAL_UINT8(0, stats.uplink_Link_quality);
}

void test_crsf_short_link_statistics_ignored()
{
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  MockSerialStream serial;
  InputCRSF input;
  input.begin(&serial, nullptr);

  CrsfMessage frame{};
  frame.prepare(CRSF_FRAMETYPE_LINK_STATISTICS);

  frame.writeU8(70);
  frame.writeU8(80);
  frame.writeU8(100);
  frame.finalize();

  queueCrsfFrame(serial, frame);

  TEST_ASSERT_EQUAL(INPUT_IDLE, input.update());

  CrsfLinkStats stats{};
  TEST_ASSERT_FALSE(input.getLinkStats(stats, 0));
}

void test_crsf_telemetry_uart_capacity()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  MockSerialStream serial;
  Telemetry::TelemetryCRSF telemetry(model);

  model.state.attitude.euler.x = 0.0f;
  model.state.attitude.euler.y = 0.0f;
  model.state.attitude.euler.z = 0.0f;

  serial.space = 9;

  TEST_ASSERT_EQUAL_INT(0, telemetry.process(serial));
  TEST_ASSERT_EQUAL_UINT32(0, serial.data.size());

  serial.space = 10;

  TEST_ASSERT_EQUAL_INT(1, telemetry.process(serial));
  TEST_ASSERT_EQUAL_UINT32(10, serial.data.size());
  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_ATTITUDE, serial.data[2]);
}

void test_crsf_attitude_wire_order()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  Telemetry::TelemetryCRSF telemetry(model);

  model.state.attitude.euler.x = 0.1f;
  model.state.attitude.euler.y = -0.2f;
  model.state.attitude.euler.z = 0.3f;

  CrsfMessage frame{};
  telemetry.attitude(frame);

  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_ATTITUDE, frame.type);
  TEST_ASSERT_EQUAL_UINT8(8, frame.size);

  TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(-2000), readCrsfU16(frame.payload));
  TEST_ASSERT_EQUAL_UINT16(1000, readCrsfU16(frame.payload + 2));
  TEST_ASSERT_EQUAL_UINT16(3000, readCrsfU16(frame.payload + 4));

  TEST_ASSERT_EQUAL_UINT8(frame.crc(), frame.payload[6]);
}

void test_group13_crsf_gps_diagnostic_gate()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(3000000UL);

  Model model;
  MockSerialStream serial;
  Telemetry::TelemetryCRSF telemetry(model);

  serial.space = 128;

    model.config.featureMask |= Espfc::FEATURE_GPS;

  auto& gps = model.state.gps;

  gps.present = true;
  gps.fix = true;
  gps.fixType = 3;
  gps.diagnosticSampleSeen = true;
  gps.lastMsgTs = 2999000u;

  TEST_ASSERT_EQUAL_INT(1, telemetry.process(serial));
  TEST_ASSERT_EQUAL_INT(1, telemetry.process(serial));
  TEST_ASSERT_EQUAL_INT(1, telemetry.process(serial));

  const auto before = serial.data.size();

  gps.diagnosticRepeated = true;

  TEST_ASSERT_EQUAL_INT(0, telemetry.process(serial));
  TEST_ASSERT_EQUAL_UINT32(before, serial.data.size());
}
void test_crsf_gps_wire_units()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  Telemetry::TelemetryCRSF telemetry(model);

  model.state.gps.location.raw.lat = 285000000;
  model.state.gps.location.raw.lon = 772000000;
  model.state.gps.location.raw.height = 123000;
  model.state.gps.velocity.raw.groundSpeed = 10000;
  model.state.gps.velocity.raw.heading = 9000000;
  model.state.gps.numSats = 12;

  CrsfMessage frame{};
  telemetry.gps(frame);

  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_GPS, frame.type);
  TEST_ASSERT_EQUAL_UINT8(17, frame.size);

  TEST_ASSERT_EQUAL_UINT16(360, readCrsfU16(frame.payload + 8));
  TEST_ASSERT_EQUAL_UINT16(9000, readCrsfU16(frame.payload + 10));
  TEST_ASSERT_EQUAL_UINT16(1123, readCrsfU16(frame.payload + 12));
  TEST_ASSERT_EQUAL_UINT8(12, frame.payload[14]);

  model.state.gps.velocity.raw.heading = -9000000;
  model.state.gps.location.raw.height = -1500;

  telemetry.gps(frame);

  TEST_ASSERT_EQUAL_UINT16(27000, readCrsfU16(frame.payload + 10));
  TEST_ASSERT_EQUAL_UINT16(998, readCrsfU16(frame.payload + 12));
}

void test_crsf_barometer_wire_format()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  Telemetry::TelemetryCRSF telemetry(model);

  model.state.baro.altitude = 650.0f;
  model.state.baro.altitudeGround = 12.3f;
  model.state.baro.vario = 1.0f;

  CrsfMessage frame{};
  telemetry.vario(frame);

  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_BARO_ALTITUDE, frame.type);
  TEST_ASSERT_EQUAL_UINT8(5, frame.size);

  TEST_ASSERT_EQUAL_UINT16(10123, readCrsfU16(frame.payload));
  TEST_ASSERT_EQUAL_UINT8(27, frame.payload[2]);
  TEST_ASSERT_EQUAL_UINT8(frame.crc(), frame.payload[3]);

  model.state.baro.vario = -1.0f;

  telemetry.vario(frame);

  TEST_ASSERT_EQUAL_INT8(-27, static_cast<int8_t>(frame.payload[2]));

  model.state.baro.altitudeGround = 0.0f;
  model.state.baro.vario = 0.0f;

  telemetry.vario(frame);

  TEST_ASSERT_EQUAL_UINT16(10000, readCrsfU16(frame.payload));
  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[2]);
}

void test_crsf_battery_percentage_limits()
{
  When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
  When(Method(ArduinoFake(), micros)).AlwaysReturn(0);

  Model model;
  Telemetry::TelemetryCRSF telemetry(model);

  model.state.battery.voltage = 12.6f;
  model.state.battery.current = 5.0f;
  model.state.battery.percentage = 125.0f;

  CrsfMessage frame{};
  telemetry.battery(frame);

  TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_BATTERY_SENSOR, frame.type);
  TEST_ASSERT_EQUAL_UINT8(10, frame.size);

  TEST_ASSERT_EQUAL_UINT16(126, readCrsfU16(frame.payload));
  TEST_ASSERT_EQUAL_UINT16(50, readCrsfU16(frame.payload + 2));
  TEST_ASSERT_EQUAL_UINT8(100, frame.payload[7]);

  model.state.battery.percentage = -10.0f;

  telemetry.battery(frame);

  TEST_ASSERT_EQUAL_UINT8(0, frame.payload[7]);
}

int main(int argc, char** argv)
{
  UNITY_BEGIN();
  RUN_TEST(test_input_crsf_rc_valid);
  RUN_TEST(test_input_frame_rate_zero_delta);
  RUN_TEST(test_input_crsf_rc_valid_no_payload);
  RUN_TEST(test_input_crsf_rc_prefix);
  RUN_TEST(test_crsf_encode_rc);
  RUN_TEST(test_crsf_decode_rc_struct);
  RUN_TEST(test_crsf_decode_rc_shift8);
  // RUN_TEST(test_crsf_decode_rc_shift32);
  RUN_TEST(test_crsf_encode_tlm);
  RUN_TEST(test_crsf_message_write_u16_u32_string);
  RUN_TEST(test_crsf_encode_msp_v1);
  RUN_TEST(test_crsf_encode_msp_v1_fragmented);
  RUN_TEST(test_crsf_encode_msp_v2);
  RUN_TEST(test_crsf_decode_msp_v1);
  RUN_TEST(test_csrf_decode_msp_v1_fragmented);
  RUN_TEST(test_crsf_message_fits_max_frame);
  RUN_TEST(test_input_crsf_parse_max_frame);
  RUN_TEST(test_crsf_encode_msp_max_chunk);
  RUN_TEST(test_crsf_decode_msp_too_short_frame);
  RUN_TEST(test_crsf_decode_msp_v1_truncated_header);
  RUN_TEST(test_crsf_decode_msp_v2_truncated_header);
  RUN_TEST(test_crsf_decode_msp_v2_size_too_large);
  RUN_TEST(test_crsf_decode_msp_continuation_too_short_frame);
  RUN_TEST(test_crsf_decode_msp_continuation_after_complete);
#if defined(ESPFC_RX_INA219_DISPLAY)
  RUN_TEST(test_crsf_rx_voltage_known_frame);
  RUN_TEST(test_crsf_rx_voltage_duplicate_timeout);
  RUN_TEST(test_crsf_rx_voltage_sensor_errors);
  RUN_TEST(test_crsf_rx_voltage_crc_and_address);
  RUN_TEST(test_crsf_rx_voltage_sequence_and_restart);
  RUN_TEST(test_crsf_rx_voltage_measurement_age);
#endif

  RUN_TEST(test_input_crsf_rc_short_frame_ignored);
  RUN_TEST(test_input_crsf_bad_crc_preserves_throttle_and_recovers);
  RUN_TEST(test_input_crsf_reinitialization_clears_parser_state);
  RUN_TEST(test_input_ibus_rc_valid);
  RUN_TEST(test_input_crsf_link_stats_do_not_refresh_commands);
  RUN_TEST(test_input_crsf_silence_across_timer_rollover);
  RUN_TEST(test_crsf_telemetry_timer_rollover);
  RUN_TEST(test_crsf_partial_frame_timeout);
  RUN_TEST(test_crsf_repeated_sync_recovery);
  RUN_TEST(test_crsf_channel_bounds);
  RUN_TEST(test_crsf_link_statistics_validity);
  RUN_TEST(test_crsf_short_link_statistics_ignored);
  RUN_TEST(test_crsf_telemetry_uart_capacity);
  RUN_TEST(test_crsf_attitude_wire_order);
  RUN_TEST(test_crsf_gps_wire_units);
  RUN_TEST(test_group13_crsf_gps_diagnostic_gate);
  RUN_TEST(test_crsf_barometer_wire_format);
  RUN_TEST(test_crsf_battery_percentage_limits);
  RUN_TEST(test_pilot_crsf_existing_decoder);
  RUN_TEST(test_invalid_crsf_does_not_refresh_signal);
  RUN_TEST(test_crsf_requires_arm_release_after_failsafe);
  RUN_TEST(test_input_sbus_signal_loss_triggers_failsafe);
  RUN_TEST(test_input_sbus_signal_loss_keeps_last_channels);
  RUN_TEST(test_input_sbus_signal_loss_keeps_frame_rate_and_recovers);

  return UNITY_END();
}
