// Runs gripper_driver.ino on a pty. Prints PWM changes to stdout.
// Fault injection: while /tmp/ardu_freeze exists the "board" stops running
// (hung / unplugged-but-port-open).
#include "Arduino.h"
#include <fcntl.h>
#include <stdlib.h>
#include <termios.h>
int g_fd = -1;
SerialPort Serial;
static auto t0 = std::chrono::steady_clock::now();
unsigned long millis() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();
}
void pinMode(int, int) {}
void analogWrite(int pin, int v) { printf("[%lu ms] PWM pin %d = %d/255\n", millis(), pin, v); fflush(stdout); }
#include "gripper_driver.ino"
int main(int argc, char ** argv) {
  const char * link = argc > 1 ? argv[1] : "/tmp/fake_arduino";
  g_fd = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(g_fd); unlockpt(g_fd);
  struct termios t; tcgetattr(g_fd, &t); cfmakeraw(&t); tcsetattr(g_fd, TCSANOW, &t);
  fcntl(g_fd, F_SETFL, O_NONBLOCK);
  unlink(link); symlink(ptsname(g_fd), link);
  printf("fake Arduino on %s (%s)\n", link, ptsname(g_fd)); fflush(stdout);
  setup();
  struct stat st;
  for (;;) {
    if (stat("/tmp/ardu_freeze", &st) != 0) loop();
    usleep(200);
  }
}
