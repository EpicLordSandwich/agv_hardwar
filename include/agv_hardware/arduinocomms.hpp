#ifndef DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP
#define DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP

#include <sstream>
#include <libserial/SerialPort.h>
#include <iostream>
#include <thread>
#include <chrono>

LibSerial::BaudRate convert_baud_rate(int baud_rate)
{
  switch (baud_rate)
  {
    case 1200: return LibSerial::BaudRate::BAUD_1200;
    case 1800: return LibSerial::BaudRate::BAUD_1800;
    case 2400: return LibSerial::BaudRate::BAUD_2400;
    case 4800: return LibSerial::BaudRate::BAUD_4800;
    case 9600: return LibSerial::BaudRate::BAUD_9600;
    case 19200: return LibSerial::BaudRate::BAUD_19200;
    case 38400: return LibSerial::BaudRate::BAUD_38400;
    case 57600: return LibSerial::BaudRate::BAUD_57600;
    case 115200: return LibSerial::BaudRate::BAUD_115200;
    case 230400: return LibSerial::BaudRate::BAUD_230400;
    default:
      std::cout << "Error! Baud rate " << baud_rate << " not supported! Default to 57600" << std::endl;
      return LibSerial::BaudRate::BAUD_57600;
  }
}

class ArduinoComms
{
public:
  ArduinoComms() = default;

  void connect(const std::string &serial_device, int32_t baud_rate, int32_t timeout_ms)
  {  
    timeout_ms_ = timeout_ms;
    serial_conn_.Open(serial_device);
    serial_conn_.SetBaudRate(convert_baud_rate(baud_rate));
    
    // Explicitly set 8N1, no flow control (critical for reliability)
    serial_conn_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    serial_conn_.SetParity(LibSerial::Parity::PARITY_NONE);
    serial_conn_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
    serial_conn_.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
    
    // Wait for Arduino DTR reset
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    
    // Flush any startup garbage
    serial_conn_.FlushIOBuffers();
  }

  void disconnect()
  {
    serial_conn_.Close();
  }

  bool connected() const
  {
    return serial_conn_.IsOpen();
  }

  // Send message with optional response reading
  std::string send_msg(const std::string &msg_to_send, bool expect_reply = true, bool print_output = false)
  {
    serial_conn_.Write(msg_to_send);
    // DrainWriteBuffer removed - not needed for small packets in cyclic loop
    
    if (!expect_reply)
    {
      return "";
    }

    std::string response = "";
    try
    {
      serial_conn_.ReadLine(response, '\r', timeout_ms_);
    }
    catch (const LibSerial::ReadTimeout&)
    {
      std::cerr << "ReadLine() timed out for message: " << msg_to_send << std::endl;
      // Flush input to prevent desynchronization
      serial_conn_.FlushInputBuffer();
    }

    if (print_output)
    {
      std::cout << "Sent: " << msg_to_send << " Recv: " << response << std::endl;
    }

    return response;
  }

  void send_empty_msg()
  {
    send_msg("\n", false);  // Don't expect reply
  }

  void read_encoder_values(int &val_1, int &val_2)
  {
    std::string response = send_msg("e\r", true);  // Expect reply

    if (response.empty())
    {
      std::cerr << "Empty encoder response" << std::endl;
      val_1 = 0;
      val_2 = 0;
      return;
    }

    std::string delimiter = " ";
    size_t del_pos = response.find(delimiter);
    
    if (del_pos == std::string::npos)
    {
      std::cerr << "Invalid encoder response format: '" << response << "'" << std::endl;
      val_1 = 0;
      val_2 = 0;
      return;
    }

    std::string token_1 = response.substr(0, del_pos);
    std::string token_2 = response.substr(del_pos + delimiter.length());

    val_1 = std::atoi(token_1.c_str());
    val_2 = std::atoi(token_2.c_str());
  }

  void set_motor_values(int val_1, int val_2)
  {
    std::stringstream ss;
    ss << "m " << val_1 << " " << val_2 << "\r";
    send_msg(ss.str(), false);  // CRITICAL: Don't expect reply from motor command
  }

  void set_pid_values(int k_p, int k_d, int k_i, int k_o)
  {
    std::stringstream ss;
    ss << "u " << k_p << ":" << k_d << ":" << k_i << ":" << k_o << "\n";
    send_msg(ss.str(), false);  // Assuming PID command also doesn't reply
  }

private:
  LibSerial::SerialPort serial_conn_;
  int timeout_ms_;
};

#endif // DIFFDRIVE_ARDUINO_ARDUINO_COMMS_HPP