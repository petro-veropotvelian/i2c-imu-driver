#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio> 
#include <csignal>
#include <fcntl.h>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <linux/i2c-dev.h>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <vector>
#include <unistd.h>

namespace
{

enum ExitCode
{
   EXIT_OK = 0,
   EXIT_INPUT_ERROR,
   EXIT_BUS_OPEN_FAILED,
   EXIT_PERMISSION_DENIED,
   EXIT_BUS_NOT_FOUND,
   EXIT_INVALID_BUS,
   EXIT_IOCTL_FAILED,
   EXIT_READ_FAILED,
   EXIT_WRITE_FAILED,
   EXIT_UNKNOWN_ERROR
};

// MPU6050 registers
constexpr uint8_t REG_DATA_START    = 0x3B; // first data register
constexpr uint8_t REG_WHO_AM_I      = 0x75; // identification register
constexpr uint8_t REG_PWR_MGMT_1    = 0x6B;
constexpr uint8_t REG_SMPLRT_DIV    = 0x19;
constexpr uint8_t REG_CONFIG        = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG   = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG  = 0x1C;

// Sensitivities for default ranges ±2g and ±250°/s
constexpr float ACCEL_SENS_2G = 16384.0f;
constexpr float GYRO_SENS_250 = 131.0f;
constexpr float G_TO_MS2      = 9.80665f;

// Control flag for correct programm interruption
volatile std::sig_atomic_t g_running = 1;
void signal_handler(int) { g_running = 0; }

// Helper: convert hex string like "0x68" to integer
bool parse_hex_address(const std::string &s, uint8_t &addr) 
{
   // Must start with "0x" or "0X" and have at least one hex digit after
   if (s.size() < 3 || !(s[0] == '0' && (s[1] == 'x' || s[1] == 'X')))
   {
      return false;
   }

   // Check that all remaining characters are valid hex digits
   for (size_t i = 2; i < s.size(); ++i)
   {
      if (!std::isxdigit(static_cast<unsigned char>(s[i])))
      {
         return false;
      }
    }

   // Convert string to integer
   unsigned long value = std::stoul(s, nullptr, 16);

   // Ensure it fits in 7-bit I2C address range (0x00–0x7F)
   if (value > 0x7F)
   {
      return false;
   }

   addr = static_cast<uint8_t>(value);
   return true;
}

// Helper function to write byte to the register
bool i2c_write_byte(int fd, uint8_t reg, uint8_t value)
{
   uint8_t buf[2] = { reg, value };
   return write(fd, buf, 2) == 2;
}

// Helper function to read N bytes from the specified register 
bool i2c_read_bytes(int fd, uint8_t reg, uint8_t *buf, size_t len)
{
   // First writer the registry address
   if (write(fd, &reg, 1) != 1)
   {
      return false;
   }
   // Then read len bytes
   ssize_t r = read(fd, buf, len);
   return (r == static_cast<ssize_t>(len));
}

// Helper function to convert 2 raw bytes into a signed 16-bit (big-endian)
int16_t to_int16_be(uint8_t higher, uint8_t lower)
{
   return static_cast<int16_t>((higher << 8) | lower);
}

struct DataSample
{
   float axel_x, axel_y, axel_z;
   float gyro_x, gyro_y, gyro_z;
   float temp_c;
};

DataSample convert_raw(const uint8_t buf[14])
{
   int16_t ax_raw = to_int16_be(buf[0], buf[1]);
   int16_t ay_raw = to_int16_be(buf[2], buf[3]);
   int16_t az_raw = to_int16_be(buf[4], buf[5]);
   int16_t temp_raw = to_int16_be(buf[6], buf[7]);
   int16_t gx_raw = to_int16_be(buf[8], buf[9]);
   int16_t gy_raw = to_int16_be(buf[10], buf[11]);
   int16_t gz_raw = to_int16_be(buf[12], buf[13]);

   DataSample ds;
   ds.axel_x = static_cast<float>(ax_raw) / ACCEL_SENS_2G;
   ds.axel_y = static_cast<float>(ay_raw) / ACCEL_SENS_2G;
   ds.axel_z = static_cast<float>(az_raw) / ACCEL_SENS_2G;

   ds.gyro_x = static_cast<float>(gx_raw) / GYRO_SENS_250;
   ds.gyro_y = static_cast<float>(gy_raw) / GYRO_SENS_250;
   ds.gyro_z = static_cast<float>(gz_raw) / GYRO_SENS_250;

   ds.temp_c = static_cast<float>(temp_raw) / 340.0f + 36.53f;
   return ds;
}

DataSample get_average_value(const std::vector<DataSample> &measured_values)
{
   DataSample avg {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
   if (measured_values.empty())
   {
      return  avg;
   }
   for (const auto &ds : measured_values)
   {
      avg.axel_x += ds.axel_x;
      avg.axel_y += ds.axel_y;
      avg.axel_z += ds.axel_z;
      avg.temp_c += ds.temp_c;
      avg.gyro_x += ds.gyro_x;
      avg.gyro_y += ds.gyro_y;
      avg.gyro_z += ds.gyro_z;
   }
   float n = static_cast<float>(measured_values.size());
   avg.axel_x /= n;
   avg.axel_y /= n;
   avg.axel_z /= n;
   avg.temp_c /= n;
   avg.gyro_x /= n;
   avg.gyro_y /= n;
   avg.gyro_z /= n;
   return avg;
}

} // anonymous namespace

int main(int argc, char* argv[])
{
   // The executable expects exactly two arguments: system file and registry
   // to communicate with I2C bus
   if (argc != 3)
   {
      std::cerr << "Usage: " << argv[0] << " <i2c-device> <hex-address>\n";
      std::cerr << "Example: " << argv[0] << " /dev/i2c-1 0x68\n";
      return EXIT_INPUT_ERROR;
   }

   std::string dev_path = argv[1];
   std::string addr_str = argv[2];
   uint8_t i2c_addr;

   if (!parse_hex_address(addr_str, i2c_addr))
   {
      std::cerr << "Invalid I2C address: " << addr_str << "\n";
      return EXIT_INPUT_ERROR;
   }
   std::signal(SIGINT, signal_handler);
   std::signal(SIGTERM, signal_handler);

   int fd = open(dev_path.c_str(), O_RDWR);
   if (fd < 0)
   {
      if (errno == EACCES)
      {
         std::perror("Permission denied opening I2C bus");
         return EXIT_PERMISSION_DENIED;
      }
      if (errno == ENOENT)
      {
         std::perror("I2C bus device not found");
         return EXIT_BUS_NOT_FOUND;
      }
      std::perror("Failed to open I2C bus");
      return EXIT_BUS_OPEN_FAILED;
   }
   if (ioctl(fd, I2C_SLAVE, i2c_addr) < 0) // device address
   {
      std::perror("Failed to set I2C address");
      close(fd);
      return EXIT_IOCTL_FAILED;
   }


   // Initialize MPU6050
   if (!i2c_write_byte(fd, REG_PWR_MGMT_1, 0x00))
   {
      std::cerr << "Failed to wake MPU-6050\n";
      close(fd);
      return EXIT_WRITE_FAILED;
   }

   uint8_t val = 0;
   if (!i2c_read_bytes(fd, REG_WHO_AM_I, &val, 1))
   {
      std::cerr << "Device identification failed!\n";
      close (fd);
      return EXIT_READ_FAILED;
   }
   if (val == i2c_addr)
   {
      std::cout << "The sensor is available\n";
   }
   else
   {
      std::cerr << "The sensor is unavailable\n";
      close (fd);
      return EXIT_READ_FAILED;
   }

   if (!i2c_write_byte(fd, REG_SMPLRT_DIV, 0x09))    // sample rate divider
   {
      std::cerr << "Failed to setup sample rate divider\n";
      close(fd);
      return EXIT_WRITE_FAILED;
   }
   if (!i2c_write_byte(fd, REG_CONFIG, 0x06))        // DLPF config
   {
      std::cerr << "Failed to setup DLPF config\n";
      close(fd);
      return EXIT_WRITE_FAILED;
   }
   if (!i2c_write_byte(fd, REG_GYRO_CONFIG, 0x00))   // ±250 °/s
   {
      std::cerr << "Failed to setup gyroscope config\n";
      close(fd);
      return EXIT_WRITE_FAILED;
   }
   if (!i2c_write_byte(fd, REG_ACCEL_CONFIG, 0x00))  // ±2 g
   {
      std::cerr << "Failed to setup accelerometer config\n";
      close(fd);
      return EXIT_WRITE_FAILED;
   }

   // Parameters for loop
   const int poll_hz = 50;                                  // polling frequency
   const std::chrono::milliseconds period(1000 / poll_hz);
   const size_t measurements_number = 10;

   std::vector<DataSample> v_measured;
   v_measured.reserve(measurements_number);

   uint8_t data[14] = {0};
   std::cout << std::fixed << std::setprecision(3);
   std::cout << "Starting MPU-6050 polling at " << poll_hz << " Hz. Press Ctrl+C to stop.\n";

   while (g_running) 
   {
      auto start = std::chrono::steady_clock::now();
      // Read 14 bytes ACCEL_X, ACCEL_Y, ACCEL_Z, TEMP, GYRO_X, GYRO_Y, GYRO_Z
      if (!i2c_read_bytes(fd, REG_DATA_START, data, sizeof(data)))
      {
         std::cerr << "I2C read failed\n";
         // optional: continue or break; here we continue after short delay
      }
      else
      {
         DataSample ds = convert_raw(data);
         // push to v_measured
         v_measured.push_back(ds);
         if (v_measured.size() > measurements_number)
         {
            v_measured.erase(v_measured.begin());
         }

         DataSample avg = get_average_value(v_measured);

         // convert accel to m/s^2 for display
         float ax_ms2 = avg.axel_x * G_TO_MS2;
         float ay_ms2 = avg.axel_y * G_TO_MS2;
         float az_ms2 = avg.axel_z * G_TO_MS2;

         std::cout << "\nAcceleration:[g] X=" << std::setw(7) << avg.axel_x
         << " Y="  << std::setw(7)  << avg.axel_y
         << " Z=" << std::setw(7) << avg.axel_z
         << " [m/s^2] X=" << std::setw(7) << ax_ms2
                      << " Y=" << std::setw(7) << ay_ms2
                      << " Z=" << std::setw(7) << az_ms2
                      << "\nGyroscope [deg/s] X=" << std::setw(6) << avg.gyro_x
                      << " Y=" << std::setw(6) << avg.gyro_y
                      << " Z=" << std::setw(6) << avg.gyro_z
                      << "\nTemperature [C]=" << std::setw(6) << avg.temp_c << "\n";
      }

      // Sleep until next period, accounting for work time
      auto elapsed = std::chrono::steady_clock::now() - start;
      if (elapsed < period) std::this_thread::sleep_for(period - elapsed);
   }

   std::cout << "\nStopping polling and closing I2C";
   printf("\nBye!\n");
   close (fd);
   return 0;
}