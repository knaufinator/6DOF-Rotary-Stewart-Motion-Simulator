#include "ControllerHandshake.h"
#include <cstdarg>
#include <cstdio>
#include <string>
#include <cassert>
static std::string output;
static void reply(const char* format, ...) {
    char buffer[256]; va_list args; va_start(args,format);
    vsnprintf(buffer,sizeof(buffer),format,args); va_end(args); output=buffer;
}
int main() {
    controller::HandshakeIdentity identity(nullptr,"test",2,"date","time");
    if(!controller::handshake_identity_query("FIXTURE?",18,262143,identity,reply)) return 1;
#if FIXTURE_HALL_MASK == 0
    const char* expected="FIXTURE:rev=1,hall_mask=0,estop_present=0,hw_estop=1,hw_all_torque=1,motion_locked=1\r\n";
#else
    const char* expected="FIXTURE:rev=1,hall_mask=63,estop_present=1,hw_estop=1,hw_all_torque=1,motion_locked=1\r\n";
#endif
    if(output!=expected) {std::fprintf(stderr,"Unexpected: %s",output.c_str());return 1;}
    return 0;
}
