#include "ECC.h"
//#include "ECDH_unit_tests.h"
// Turns the 'PRG' button into the power button, long press is off
#define HELTEC_POWER_BUTTON // must be before "#include <heltec_unofficial.h>"

#include <heltec_unofficial.h>
void setup() {
  // put your setup code here, to run once:
  heltec_setup();
  //debug_ECDH();
  //test_ECDH();
  //test_basepoint_mult();
  //test_rfc7748_basepoint();
  //test_x25519_suite();
  //test_x25519_core();
  test_mod_inv();
  test_practical_ecdh();
}

void loop() {
  // put your main code here, to run repeatedly:

}