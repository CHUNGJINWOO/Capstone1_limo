# CLEAR는 지정한 요청의 한시적 충돌 증거다. 다른 안전 상태를 해제하는 권한은 없다.
uint64 gate_boot
uint64 motion_epoch
uint64 request_id
uint64 guard_boot
int64 request_steady_ns
int64 valid_until_steady_ns
int64 scan_stamp_ns
int64 odom_stamp_ns
uint64 processing_ns
string reason
