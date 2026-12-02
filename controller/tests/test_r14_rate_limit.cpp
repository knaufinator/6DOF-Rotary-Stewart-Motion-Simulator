// r14::RateLimit (COM:RATEMAX): the working maximum of the pose rate and its settings store.
#include "R14RateLimit.h"
#include <cstdio>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
using r14::PoseTune;
using r14::RateLimit;
static int checks=0;
static void require(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
static std::map<std::string,int32_t> store;
static bool fails=false;
static int reads=0,writes=0;
static bool get(const char* key,int32_t* value){++reads;auto it=store.find(key);if(it==store.end())return false;*value=it->second;return true;}
static bool set(const char* key,int32_t value){if(fails)return false;++writes;store[key]=value;return true;}
int main(){try{
 const int32_t hard=PoseTune::kRateCeiling,low=PoseTune::kRateMin;
 require(hard==250000 && low==2000,"limits of this build");
 // Nothing saved, or no store at all: the hard limit, as before the setting existed.
 {RateLimit l;require(l.cur==hard,"default is not the hard limit");
  l.load(nullptr);require(l.cur==hard,"no store");
  for(int i=0;i<=RateLimit::kSlots;++i)require(l.saved[i]==-1,"saved without a store");
  l.load(get);require(l.cur==hard && reads==RateLimit::kSlots+1,"empty store");
  require(l.bound(hard)==hard && l.bound(20000)==20000,"bound at the default");
  require(!l.save(0,nullptr) && !l.save(1,nullptr),"saved without a store");}
 // Keys: NVS takes 15 characters at most, and each slot has its own.
 {for(int i=0;i<=RateLimit::kSlots;++i){
   require(RateLimit::key(i) && std::strlen(RateLimit::key(i))<=15,"key length");
   for(int k=0;k<i;++k)require(std::strcmp(RateLimit::key(i),RateLimit::key(k))!=0,"two slots share a key");}
  require(!std::strcmp(RateLimit::key(0),"pose_rmax") && !std::strcmp(RateLimit::key(4),"pose_rmax4"),"key names");
  require(!RateLimit::key(-1) && !RateLimit::key(RateLimit::kSlots+1),"key of no slot");}
 // Bounds of a set: the floor and the hard limit themselves, nothing outside.
 {RateLimit l;
  require(l.set(low) && l.cur==low && l.set(hard) && l.cur==hard,"limits refused");
  require(!l.set(low-1) && !l.set(hard+1) && !l.set(0) && !l.set(-1) && !l.set(INT32_MAX) && !l.set(INT32_MIN) && l.cur==hard,"out of range taken");
  require(l.set(123456) && l.bound(200000)==123456 && l.bound(123456)==123456 && l.bound(123455)==123455,"bound");}
 // Save and recall.
 {store.clear();writes=0;RateLimit l;
  require(l.set(150000) && l.save(2,set) && store.at("pose_rmax2")==150000 && l.saved[2]==150000 && writes==1,"preset save");
  require(!store.count("pose_rmax") && l.saved[0]==-1,"a preset save touched the boot value");
  require(l.set(60000) && l.save(0,set) && store.at("pose_rmax")==60000 && l.saved[0]==60000,"boot save");
  require(l.recall(2) && l.cur==150000 && l.recall(0) && l.cur==60000,"recall");
  require(!l.recall(1) && !l.recall(3) && !l.recall(-1) && !l.recall(5) && l.cur==60000,"recall of nothing");
  require(!l.save(5,set) && !l.save(-1,set) && writes==2,"save to no slot");
  fails=true;require(l.set(70000) && !l.save(1,set) && l.saved[1]==-1 && !store.count("pose_rmax1") && l.cur==70000,"a failed write was booked");fails=false;
  // The next boot.
  RateLimit n;n.load(get);
  require(n.cur==60000 && n.saved[0]==60000 && n.saved[2]==150000 && n.saved[1]==-1 && n.saved[3]==-1 && n.saved[4]==-1,"boot load");}
 // What a store may hold that is not a rate of this build is ignored, never clamped.
 {for(int32_t bad:{hard+1,low-1,0,-1,INT32_MAX,INT32_MIN,500000}){
   store.clear();store["pose_rmax"]=bad;store["pose_rmax1"]=bad;store["pose_rmax3"]=100000;
   RateLimit l;l.load(get);
   require(l.cur==hard && l.saved[0]==-1 && l.saved[1]==-1 && l.saved[3]==100000,"a stored value out of range was taken");
   require(!l.recall(0) && !l.recall(1) && l.recall(3) && l.cur==100000,"recall after a bad store");}
  store.clear();store["pose_rmax"]=hard;{RateLimit l;l.load(get);require(l.cur==hard && l.saved[0]==hard,"hard limit as boot value");}
  store.clear();store["pose_rmax"]=low;{RateLimit l;l.load(get);require(l.cur==low,"floor as boot value");}}
 std::printf("r14 rate limit: %d checks ok\n",checks);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"FAILED after %d checks: %s\n",checks,e.what());return 1;}}
