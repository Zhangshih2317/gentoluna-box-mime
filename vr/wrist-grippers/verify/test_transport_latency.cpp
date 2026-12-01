#ifdef WRIST_BASELINE_HEADER
#include WRIST_BASELINE_HEADER
#else
#include "../wrist_adapter.hpp"
#endif
#include "fake_drive.hpp"
#include <iostream>
#include <mutex>

using namespace wrist;
namespace {
FakeDrive drive;
Bytes response;
unsigned reads=0, writes=0, starts=0, stops=0, drops=0;
std::vector<unsigned> poll_timeouts;
std::vector<Clock::time_point> clears,sends;
bool drop_write_ack=false;
}
int FX_L1_Terminal_ClearData(FXTerminalType) {response.clear();clears.push_back(Clock::now());return 0;}
int FX_L1_Terminal_SetData(FXTerminalType,FXChnType channel,unsigned,unsigned char data[64],unsigned len,unsigned *stamp) {
    assert(channel==FX_CHN_485A);*stamp=0;sends.push_back(Clock::now());
    Bytes f(data,data+len);response=drive.exchange(f);
    if(f[1]==3){++reads;if(drops){--drops;response.clear();}}
    else {++writes;if(f[1]==6){if(f[5]==1)++starts;else ++stops;}if(drop_write_ack)response.clear();}
    return 0;
}
int FX_L1_Terminal_GetData(FXTerminalType,unsigned timeout,FXChnType *channel,unsigned char data[64],unsigned *stamp) {
    poll_timeouts.push_back(timeout);*stamp=0;*channel=FX_CHN_485A;
    if(response.empty())return FUNC_RET_OPERATION_TIMEOUT;
    const auto n=std::min<size_t>(3,response.size());std::copy_n(response.begin(),n,data);response.erase(response.begin(),response.begin()+n);return n;
}
int main() {
    std::mutex sdk_mutex;SharedTerminal bus;bus.sdk_mutex=&sdk_mutex;bus.retry_quiet_reads=true;
    bus.before_start=[]{};Motor<SharedTerminal> motor(bus,0);
    std::vector<double> delays;
    for(int i=0;i<6;++i){auto t=Clock::now();motor.prepare(i%2?0:9000,60,60,false);motor.command(false);delays.push_back(std::chrono::duration<double,std::milli>(Clock::now()-t).count());}
    require(starts==6 && writes==12,"benchmark duplicated an actuating write");
    require(drive.params==Words({0,0,60,60,60,60}),"physical command parameters changed");
    for(size_t i=1;i<clears.size();++i)
        require(clears[i]-sends[i-1]>=8ms,"quiet interval unexpectedly removed");
    const auto before_starts=starts,before_writes=writes;
    drops=2;auto t=Clock::now();bool succeeded=false;
    try{motor.checked_status();succeeded=true;}catch(const EmptyRegisterReply&){}
    auto retry_ms=std::chrono::duration<double,std::milli>(Clock::now()-t).count();
    require(succeeded && drops==0,"two lost quiet read replies were not recovered");
    require(starts==before_starts && writes==before_writes,"read recovery actuated the drive");
    drops=3;bool inhibited=false;
    try{motor.checked_status();}catch(const EmptyRegisterReply&){inhibited=true;}
    require(inhibited && drops==0,"sustained loss must still fail closed");
    bus.retry_quiet_reads=false;bus.retry_live_reads=true;drops=2;
    inhibited=false;try{motor.checked_status();}catch(const EmptyRegisterReply&){inhibited=true;}
    require(inhibited && drops==0,"moving supervision must retain its two-read loss boundary");
    drop_write_ack=true;const auto old_starts=starts;
    bool missing=false;try{motor.command(false);}catch(const MissingStartAck&){missing=true;}
    require(missing && starts==old_starts+1,"missing start ACK retried an actuating write");
    drop_write_ack=false;bus.before_start=[] {throw std::runtime_error("cancelled");};
    const auto old_writes=writes;bool cancelled=false;
    try{motor.command(false);}catch(const std::runtime_error&){cancelled=true;}
    require(cancelled && writes==old_writes,"cancelled trigger still reached the SDK");
    std::sort(delays.begin(),delays.end());
    std::cout<<"{\"simulated\":true,\"prepare_and_start_median_ms\":"<<delays[3]<<",\"two_quiet_losses_ms\":"<<retry_ms<<",\"checks\":\"parameters, fragmented replies, bounded read retries, moving loss boundary, non-replayed writes, cancellation\",\"starts\":"<<starts<<"}"<<std::endl;
}
