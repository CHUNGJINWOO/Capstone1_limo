# d46 후보 패치(1회 적용). 배포본 사본에만 적용한다. 각 치환은 정확히 한 곳이어야 하며 아니면 멈춘다.
import sys
R = sys.argv[1] + '/explore_overlay/src/explore/'
def sub(f, old, new):
    s = open(R + f).read()
    assert s.count(old) == 1, (f, old[:60], s.count(old))
    open(R + f, 'w').write(s.replace(old, new))

H = 'include/explore/frontier_search.h'
sub(H, "  std::vector<Frontier> searchFrom(geometry_msgs::msg::Point position);\n",
"""  std::vector<Frontier> searchFrom(geometry_msgs::msg::Point position);

  /**
   * @brief [d46] 탐색 BFS가 지나갈 수 있는 비용 상한(0이면 원래 동작: 비용 0 칸만).
   * 학습 메모: 252는 '내접(INSCRIBED=253) 미만', 즉 원형 로봇 중심이 놓여도 겹치지 않는 칸 전부다.
   * 비용 0만 따라가면 팽창 띠가 좁은 통로를 끊어 그 너머 미탐색 경계가 '없음'이 된다. 253 이상은 받지 않는다.
   */
  void setMaxTraversableCost(int cost) { max_cost_ = static_cast<unsigned char>(cost < 0 ? 0 : (cost > 252 ? 252 : cost)); }
""")
sub(H, "  rclcpp::Logger logger_;\n};", "  rclcpp::Logger logger_;\n  unsigned char max_cost_{0};   // [d46] 0 = 원래 동작\n};")

C = 'src/frontier_search.cpp'
sub(C, """  if (nearestCell(clear, pos, FREE_SPACE, *costmap_)) {
    bfs.push(clear);""", """  if (max_cost_ > 0 && map_[pos] <= max_cost_) {
    bfs.push(pos);   // [d46] 로봇 칸이 지나갈 수 있는 칸이면 그 자리에서 시작(가까운 비용 0 칸이 막힌 주머니일 수 있다)
  } else if (nearestCell(clear, pos, FREE_SPACE, *costmap_)) {
    bfs.push(clear);""")
sub(C, "      if (map_[nbr] <= map_[idx] && !visited_flag[nbr]) {",
"""      // [d46] 상한이 있으면 상한 이하 칸을 모두 이어 간다(미탐색=255, 내접=253, 장애=254는 상한 252를 넘어 지나가지 않는다)
      const bool step = max_cost_ > 0 ? map_[nbr] <= max_cost_ : map_[nbr] <= map_[idx];
      if (step && !visited_flag[nbr]) {""")
sub(C, "    if (map_[nbr] == FREE_SPACE) {", "    if (map_[nbr] <= max_cost_) {   // [d46] max_cost_=0이면 FREE_SPACE(0)와 같다")

E = 'include/explore/explore.h'
sub(E, "  void returnToInitialPose(void);\n", """  void returnToInitialPose(void);

  // [d46] 시작점 복귀는 '전체 취소' 응답을 받은 뒤 잠시 두고 보낸다. 순번이 바뀌었으면(일시정지·재개) 보내지 않는다.
  void cancelAllThenReturn(void);
  rclcpp::TimerBase::SharedPtr return_timer_;
  uint64_t return_seq_{0};
  // [d46] 프런티어 0이 이 시간 동안 이어질 때만 탐색 완료로 본다(0 = 원래 동작: 한 번 비면 끝)
  double empty_confirm_s_{0.0};
  bool empty_pending_{false};
  rclcpp::Time empty_since_;
""")

M = 'src/explore.cpp'
sub(M, """  this->declare_parameter<bool>("return_to_init", false);
""", """  this->declare_parameter<bool>("return_to_init", false);
  this->declare_parameter<int>("search_max_cost", 0);          // [d46] 0 = 원래 동작, 252 = 내접 미만 칸까지 이어서 탐색
  this->declare_parameter<double>("empty_confirm_s", 0.0);     // [d46] 프런티어 0 확인 시간 s
""")
sub(M, """                                                 min_frontier_size, logger_);
""", """                                                 min_frontier_size, logger_);
  int search_max_cost = 0;
  this->get_parameter("search_max_cost", search_max_cost);
  this->get_parameter("empty_confirm_s", empty_confirm_s_);
  search_.setMaxTraversableCost(search_max_cost);
  RCLCPP_INFO(logger_, "[d46] search_max_cost=%d empty_confirm_s=%.1f", search_max_cost, empty_confirm_s_);
""")
sub(M, """void Explore::makePlan()
{
""", """void Explore::makePlan()
{
  // [d46] 정지(일시정지·완료) 뒤에 늦게 도착한 목표 결과가 새 목표를 보내지 않게 막는다. resume()은 타이머를 되살린 뒤 부른다.
  if (exploring_timer_ && exploring_timer_->is_canceled()) {
    return;
  }
""")
sub(M, """  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");""", """  if (frontiers.empty() && empty_confirm_s_ > 0.0) {
    // [d46] 비용지도 갱신 순간의 일시적인 0을 완료로 보지 않는다. 확인하는 동안 새 목표는 보내지 않는다.
    if (!empty_pending_) {
      empty_pending_ = true;
      empty_since_ = this->now();
      RCLCPP_WARN(logger_, "[d46] No frontiers; confirming for %.0f s before stopping.", empty_confirm_s_);
      return;
    }
    if ((this->now() - empty_since_).seconds() < empty_confirm_s_) {
      return;
    }
  } else if (!frontiers.empty()) {
    empty_pending_ = false;
  }

  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");""")
sub(M, """  move_base_client_->async_cancel_all_goals();
  exploring_timer_->cancel();

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}""", """  exploring_timer_->cancel();
  empty_pending_ = false;
  ++return_seq_;                 // [d46] 예약된 복귀가 있으면 무효로 만든다
  if (return_timer_) {
    return_timer_->cancel();
  }

  if (return_to_init_ && finished_exploring) {
    cancelAllThenReturn();       // [d46] 원래 코드는 취소 직후 복귀를 보내 자기 복귀 목표까지 취소됐다
  } else {
    move_base_client_->async_cancel_all_goals();
  }
}

void Explore::cancelAllThenReturn()
{
  const uint64_t seq = return_seq_;
  // 취소 응답이 오지 않으면 복귀하지 않는다(움직이지 않는 쪽).
  move_base_client_->async_cancel_all_goals([this, seq](auto) {
    if (seq != return_seq_) {
      return;
    }
    return_timer_ = this->create_wall_timer(std::chrono::seconds(2), [this, seq]() {
      return_timer_->cancel();   // 한 번만
      if (seq == return_seq_) {
        returnToInitialPose();
      }
    });
  });
}""")
sub(M, """  resuming_ = true;
""", """  resuming_ = true;
  empty_pending_ = false;
  ++return_seq_;                 // [d46] 재개하면 예약된 복귀는 버린다
  if (return_timer_) {
    return_timer_->cancel();
  }
""")
