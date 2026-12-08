from pathlib import Path
import subprocess
p = Path(__file__).parent
src = (p/'candidate/astra_camera/src/ob_camera_node.cpp').read_text()
clean = src[src.index('void OBCameraNode::clean() {'):src.index('void OBCameraNode::stopStreams()')]
harness = r'''
#include <atomic>
#include <cassert>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <chrono>
struct Stream { int *destroyed; void destroy() { ++*destroyed; } };
const std::vector<int> IMAGE_STREAMS{0};
class OBCameraNode {
public:
 std::mutex cleanup_mutex_; bool cleaned_=false; std::atomic_bool is_running_{true};
 std::condition_variable tf_cv_; std::shared_ptr<std::thread> tf_thread_;
 std::shared_ptr<Stream> streams_[1]; int stopped=0;
 void stopStreams(){ ++stopped; }
 void clean();
};
''' + clean + r'''
int main(){
 { OBCameraNode x; int n=0; x.streams_[0]=std::make_shared<Stream>(Stream{&n}); x.clean(); x.clean(); assert(n==1 && x.stopped==1 && !x.is_running_); }
 { OBCameraNode x; std::mutex m; std::atomic_bool ready{false}; x.tf_thread_=std::make_shared<std::thread>([&]{ std::unique_lock<std::mutex> lk(m); ready=true; x.tf_cv_.wait_for(lk,std::chrono::seconds(3),[&]{return !x.is_running_;}); }); while(!ready) std::this_thread::yield(); x.clean(); assert(!x.tf_thread_->joinable()); }
 { OBCameraNode x; int n=0; x.streams_[0]=std::make_shared<Stream>(Stream{&n}); std::vector<std::thread> t; for(int i=0;i<8;++i)t.emplace_back([&]{x.clean();}); for(auto& v:t)v.join(); assert(n==1 && x.stopped==1); }
}
'''
(p/'cleanup_harness.cpp').write_text(harness)
subprocess.run(['g++','-std=c++17','-g','-O1','-pthread','-fsanitize=address,undefined','-fno-omit-frame-pointer',str(p/'cleanup_harness.cpp'),'-o',str(p/'cleanup_harness')],check=True)
subprocess.run([str(p/'cleanup_harness')],check=True)
print('PASS: actual clean() body, null / live thread / repeat / concurrent cleanup (ASan+UBSan, stubs)')
