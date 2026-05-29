/* 
 *  Example code for streaming data from the Two Axis ADS sensor.
 *  By: Nick Rudh @ Nitto Bend Technologies
 *  Date: 1/15/2025
 *  
 * This software is provided "as is", without any warranty of any kind, express or implied,
 * including but not limited to the warranties of merchantability, fitness for a particular purpose,
 * and noninfringement. In no event shall the authors or copyright holders be liable for any claim,
 * damages, or other liability, whether in an action of contract, tort, or otherwise, arising from,
 * out of, or in connection with the software or the use or other dealings in the software.
 */

#if defined(ARDUINO_SAMD_ZERO) && defined(SERIAL_PORT_USBVIRTUAL)
  #define Serial SERIAL_PORT_USBVIRTUAL
#endif

#include "Arduino.h"
#include "ads_two_axis.h"

#define ADS_RESET_PIN (4)
#define ADS_INTERRUPT_PIN (3)

void ads_data_callback(float *sample);
void deadzone_filter(float *sample);
void signal_filter(float *sample);
void parse_serial_port(void);

float ang[2];
volatile bool newData = false;

void signal_filter(float *sample)
{
  static float filter_samples[2][6];

  for(uint8_t i = 0; i < 2; i++)
  {
    filter_samples[i][5] = filter_samples[i][4];
    filter_samples[i][4] = filter_samples[i][3];
    filter_samples[i][3] = sample[i];
    filter_samples[i][2] = filter_samples[i][1];
    filter_samples[i][1] = filter_samples[i][0];

    filter_samples[i][0] = filter_samples[i][1] * 0.36952737735124147f - 0.19581571265583314f * filter_samples[i][2] + 0.20657208382614792f * (filter_samples[i][3] + 2 * filter_samples[i][4] + filter_samples[i][5]);

    sample[i] = filter_samples[i][0];
  }
}

void deadzone_filter(float *sample)
{
  static float prev_sample[2];
  float dead_zone = 0.5f;

  for(uint8_t i = 0; i < 2; i++)
  {
    if(fabs(sample[i] - prev_sample[i]) > dead_zone)
      prev_sample[i] = sample[i];
    else
      sample[i] = prev_sample[i];
  }
}

void ads_data_callback(float *sample)
{
  signal_filter(sample);
  deadzone_filter(sample);

  ang[0] = sample[0];
  ang[1] = sample[1];

  newData = true;
}

void setup()
{
  Serial.begin(115200);
  delay(2000);

  ads_init_t init;

  init.sps = ADS_100_HZ;
  init.ads_sample_callback = &ads_data_callback;
  init.reset_pin = ADS_RESET_PIN;
  init.datardy_pin = ADS_INTERRUPT_PIN;

  int ret_val = ads_two_axis_init(&init);

  if(ret_val == ADS_OK)
    Serial.println("READY");
  else
    Serial.println("ERROR");

  delay(100);
  ads_two_axis_run(true);
}

void loop()
{
  if(newData)
  {
    newData = false;

    Serial.print(ang[0], 3);
    Serial.print(",");
    Serial.println(ang[1], 3);
  }

  if(Serial.available())
    parse_serial_port();
}

void parse_serial_port(void)
{
  char key = Serial.read();

  if(key == '0')
    ads_two_axis_calibrate(ADS_CALIBRATE_FIRST, 0);
  else if(key == 'f')
    ads_two_axis_calibrate(ADS_CALIBRATE_FLAT, 90);
  else if(key == 'p')
    ads_two_axis_calibrate(ADS_CALIBRATE_PERP, 90);
  else if(key == 'c')
    ads_two_axis_calibrate(ADS_CALIBRATE_CLEAR, 0);
  else if(key == 'r')
    ads_two_axis_run(true);
  else if(key == 's')
    ads_two_axis_run(false);
  else if(key == 'h')
    ads_two_axis_set_sample_rate(ADS_200_HZ);
  else if(key == 'u')
    ads_two_axis_set_sample_rate(ADS_10_HZ);
  else if(key == 'n')
    ads_two_axis_set_sample_rate(ADS_100_HZ);
}