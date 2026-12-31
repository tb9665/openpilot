#!/usr/bin/env bash
# Run in an isolated copy of the pinned source tree with the logging files overlaid.
# See LOGGING_POWER.md for the toolchain and directory layout.
set -euo pipefail
root=$PWD
# A zero-filled short board report must never be mistaken for confirmed SILENT.
if [[ $(sha256sum selfdrive/pandad/panda.cc | cut -d" " -f1) == af25100b0581980af707cbeae35fabd0af6e65381749b88f545a701fd82aef86 ]]; then
  patch --batch -p1 < selfdrive/pandad/health_lengths.patch
fi
echo "4a9049a11643705f5e7e0029f88e0fc50c455b29951c3e4510776658b024c658  selfdrive/pandad/panda.cc" | sha256sum --check
sysroot=$root/tools
export PATH="$sysroot/usr/bin:$root/host:$PATH"
export LD_LIBRARY_PATH="$sysroot/usr/lib/x86_64-linux-gnu"
obj=$(mktemp -d "$root/logging-build.XXXXXXXX")
mkdir -p cereal/gen/cpp
capnp compile --src-prefix=cereal cereal/{log,car,legacy,custom}.capnp -o c++:cereal/gen/cpp/
python3 cereal/services.py > cereal/services.h

flags=(--target=aarch64-linux-gnu --gcc-toolchain="$sysroot/usr" --sysroot="$sysroot"
       -std=c++17 -O2 -g0 -ffunction-sections -fdata-sections -fPIC -mcpu=cortex-a57
       -DQCOM2 '-DSWAGLOG="common/swaglog.h"' -I. -Imsgq_repo -Ithird_party
       -Icapnproto-c++-1.0.2/src -Itools/usr/include/libusb-1.0
       -idirafter "$sysroot/usr/aarch64-linux-gnu/include" -Wno-reorder-init-list -pthread)
for src in selfdrive/pandad/{main,pandad,panda,panda_comms,spi}.cc \
           common/{params,swaglog,util,watchdog,ratekeeper,gpio}.cc third_party/json11/json11.cpp \
           cereal/messaging/socketmaster.cc msgq_repo/msgq/{ipc,event,impl_zmq,impl_msgq,impl_fake,msgq}.cc
do
  clang++-10 "${flags[@]}" -c "$src" -o "$obj/$(basename "$src").o"
done
aarch64-linux-gnu-ar rcs "$obj/common.a" "$obj"/{params,swaglog,util,watchdog,ratekeeper,gpio}.cc.o
aarch64-linux-gnu-ar rcs "$obj/msgq.a" "$obj"/{ipc,event,impl_zmq,impl_msgq,impl_fake,msgq}.cc.o
aarch64-linux-gnu-g++-9 --sysroot="$sysroot" -no-pie -o "$obj/pandad" \
  "$obj"/{main,pandad,panda,panda_comms,spi}.cc.o -Wl,--gc-sections,--as-needed,--no-undefined \
  -Wl,-rpath,/data/openpilot/third_party/acados/larch64/lib:/usr/local/lib \
  -Wl,-rpath-link,"$sysroot/lib/aarch64-linux-gnu:$sysroot/usr/lib/aarch64-linux-gnu:$sysroot/usr/aarch64-linux-gnu/lib:$root/arm/.libs" \
  -Larm/.libs -Ltools/usr/lib/aarch64-linux-gnu -Ltools/lib/aarch64-linux-gnu -l:libusb-1.0.so.0 \
  "$obj"/{common.a,json11.cpp.o,socketmaster.cc.o,msgq.a} -lzmq -lcapnp -lkj -lpthread
sha256sum "$obj/pandad"
