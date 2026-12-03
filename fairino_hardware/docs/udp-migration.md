# SDK 2.3.8 UDP 실험 기록

현재 드라이버 package `0.0.11`은 TCP/XML-RPC(`comType=0`)를 사용한다.
현재 전송 방식은 [TCP 재사용 기록](tcp-reuse.md)을 따른다. 아래 UDP adapter는
비활성 실험으로 보존하며, 미확인 응답 차단 정책은 선택된 TCP 경로에 적용되지 않는다.

## UDP 후보 0.0.10의 당시 상태

메인 workspace의 `src/frcobot_ros2`, branch `feature/fairino-servoj-udp`에서 작업했다.
당시 package는 `0.0.10`, SDK patch는 `2.3.8-mf-udp-2`였다. 실기 활성화는 완료하지 않았다.
이 후보는 별도 build/install 경로로 검증했고 메인 설치 파일 교체·재시작·이동을 수행하지 않았다.

초기 UDP 후보는 수신 본문 `1`을 SDK errno로 전달해 활성화에 실패했다.
별도로 실컨트롤러 CNDE 헤더 count는 502개 연속 0이었지만 본문의 시간은 증가했다.
초기 loopback fixture가 성공 본문 0과 증가하는 헤더 count를 가정해 두 차이를 놓쳤다.
이전 `udp-validation/` 결과는 당시 fixture에 대한 역사적 기록이며 실기 호환성 증거가 아니다.

## 기준과 변경 범위

- 기존 MF driver: `939cb8d5e7959b5777db7e8df1358e305972baeb`, SDK 2.3.2.
- 공식 SDK tag `v2.3.8-robot3.9.8`, commit `307b7cc64425a78a5e43c1f935fac2d21b86d772`.
- 소스 `libfairino/src/`, 공개 헤더 `libfairino/include/`, 원본 해시와 패치 목록은
  [UPSTREAM.json](../libfairino/UPSTREAM.json)에 기록한다.
- 빌드는 `libfairino_mf_udp.so.2.3.8`을 사용한다. 옛 2.3.2 `.so`와 혼용하지 않는다.
- 변경은 `fairino_hardware` 내부다. PBVS, MoveIt Servo, 상위 메시지·action·모델은 유지한다.

## UDP 응답 계약: 확인 전 차단

ros2_control의 Start/ServoJ/End는 단일 UDP 소켓으로 20007에 한 번 송신하고,
같은 peer·프레임 번호·명령 ID의 정상 형식 응답을 최대 60ms 기다린다.
자동 재전송이나 XML-RPC 자동 전환은 없다. timeout 뒤에도 요청 번호를 소비한다.

공식 SDK 함수의 전송 성공 반환과 raw 수신 callback은 서로 다른 계약이다.
명령 ID 689/376/690의 본문 `0`, `1`, 음수·다른 정수를 실행 성공/실패로 변환하는
공식 표는 확인하지 못했다. 따라서 **현재 모든 일치 응답은
`ERR_MF_UDP_REPLY_UNVERIFIED (-10001)`로 반환한다.** 누락·틀린 형식·잘못된 상관관계는
`-16`, 송신 실패는 통신 오류다. `-10001`은 컨트롤러 고장 코드가 아니라 MF 어댑터의
검증 부족을 나타낸다. 기존 진행 ACK, 성공 목표 캐시 갱신, 자동 재개를 허용하지 않는다.

원문은 기존 `SetCmdRpyCallback`으로 보존한다. 동기 전송부에서 stderr나 파일에 쓰지 않아
로그 파이프 지연이 응답 대기 뒤에 추가되지 않게 한다. callback에서 SDK/CloseRPC 재진입은
지원하지 않으며 callback 자체도 짧게 처리해야 한다. 현재 driver는 callback을 등록하지 않는다.
시험 probe는 원문을 모았다가 receiver 종료 후 출력한다.

다음 단계는 제조사가 **이 컨트롤러 버전의** 각 명령 성공·거절 응답과 회신 시점
(수신/큐 수락/실행)을 확인하는 것이다. `1=성공`을 임의로 설정하거나 성공을 허용하는
우회 옵션을 제공하지 않는다. 공식 SDK의 송신 성공만으로 상위 진행을 승인하지 않는다.

근거:
- [공식 UDP 구현](https://github.com/FAIR-INNOVATION/fairino-cpp-sdk/blob/307b7cc64425a78a5e43c1f935fac2d21b86d772/libfairino/src/src/ComClient/FRUdpClient.cpp)
- [공식 실행 결과 callback](https://fairino-doc-zhs.readthedocs.io/3.9.8/SDKManual/CPPRobotOthers.html)

## CNDE 최신성과 초기 활성화

상태 수신은 TCP 20005다. 명령 UDP 20007과 별개다.

1. 완전한 길이의 상태 패킷에서 RobotTime의 INT32 달력값을 축소 변환 전에 검증한다.
   같은 시각은 새 관측으로 세지 않는다. 정상 시각 증가 때만 내부 호환 sequence를 증가시킨다.
2. `GetRobotRealTimeState().frame_cnt`는 이 8bit sequence다. CNDE 원본 헤더 count는
   내부 legacy mirror에 보존하지만 driver getter의 번호와 의미가 다르다.
3. getter 반복은 sequence나 시간을 갱신하지 않는다. 첫 정상 패킷 전과 마지막 실제 시각
   증가 이후 100ms 초과는 실패한다. driver의 100ms 한계도 그대로 유지한다.
4. 시각 누락·잘못된 날짜·역행은 실패로 고정한다. 자동 재접속으로 시각 기준을 지우지 않는다.
   명시적 새 SDK 연결에서만 초기화한다. 컨트롤러 시계 조정도 이 차단을 만들 수 있다.
5. read, stop/flush, rearm, progress, SDK watchdog이 같은 검증된 관측 순서를 사용한다.
   원본 헤더 번호가 고정돼도 재접속 비활성화 때문에 가짜 통신 오류를 만들지 않는다.
6. 활성화는 ResetAllError 전, RobotEnable 전, ServoMoveStart 전에 최신·유한한 6관절
   snapshot을 확인한다. 초기 hold 목표도 마지막 검증된 snapshot에서 만든다.

RobotTime을 포함하지 않는 사용자 지정 CNDE recipe는 이 호환 getter에서 실패한다.
이 adapter는 기존 MF 100ms 상태 계약을 위한 것이며 임의의 저속 CNDE recipe 지원을
의미하지 않는다. 직접 legacy getter 전체를 thread-safe하게 바꾼 작업도 아니다.

## 검증과 배포 경계

오프라인 시험은 외부 네트워크 없는 `unshare -Urn`의 고정 loopback 주소만 사용한다.
probe는 자신의 빌드 SDK 경로를 명시해 메인에 설치된 이전 라이브러리를 잘못 시험하지 않는다.
driver 시험은 SDK mock과 연결해 실제 장비 접속을 할 수 없다.

검증 원본과 실행 결과는 workspace의 `build/fairino_udp_fix/evidence/`에 기록한다.
새 시험의 정상 응답 수신 통과는 명령 실행 성공을 뜻하지 않는다. `-10001` 차단이 기대값이다.
실기 Start/End·자세 유지·취소·소폭 이동은 응답 계약 확인 이후 별도 검증 대상이다.

`StopMotion`, enable/reset, queue 조회·비우기는 기존 XML-RPC/TCP 경로이며,
문자열 command server의 기본 transport도 유지한다. 8bit UDP 요청 번호가 256회 전의
아주 늦은 응답과 겹칠 수 있다는 wire 제한은 남는다. 물리적 실행 성공을 이 번호만으로
판단하지 않는다.

롤백은 driver/SDK 설치 묶음 전체를 함께 선택해야 한다. 새 header/driver에 이전 `.so`만
덮어쓰지 않는다. 이전 TCP 설치와 UDP worktree는 별도로 보존한다.
