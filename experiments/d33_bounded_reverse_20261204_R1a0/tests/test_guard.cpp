#include <cstdio>
#include "limo_base/command_guard.h"
using AgileX::CommandGuard;
int fails=0,total=0;
#define CHECK(c) do{++total; if(!(c)){++fails; std::printf("FAIL %s\n",#c);}}while(0)
int main(){
  std::array<double,6> back{-0.05,0,0,0,0,0}, far{-0.06,0,0,0,0,0}, turn{-0.05,0,0,0,0,0.1}, fwd{0.15,0,0,0,0,0};
  CHECK(!CommandGuard::valid(back)); CHECK(CommandGuard::valid(back,0.05)); CHECK(!CommandGuard::valid(far,0.05)); CHECK(!CommandGuard::valid(turn,0.05)); CHECK(CommandGuard::valid(fwd)); CHECK(CommandGuard::valid(fwd,0.05));
  CommandGuard d(0); CHECK(d.reverseLimit()==0.0); CommandGuard big(0,1.0); CHECK(big.reverseLimit()==0.05); CommandGuard neg(0,-1.0); CHECK(neg.reverseLimit()==0.0);
  std::printf("%d/%d passed\n",total-fails,total); return fails?1:0; }
