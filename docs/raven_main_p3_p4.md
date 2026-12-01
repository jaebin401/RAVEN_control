# raven_main P3·P4 구현·조작·검증 보고서

2026-12-02 · 기준 HEAD `22c49ab6afafb6de4f4662d97e8b2a3e110a6555`

**로봇 엔지니어 안전 리뷰 전.** 이 문서는 Mac의 모의 CAN 검증 결과다. Ubuntu 빌드, SocketCAN, RS02와 실제 로봇의 동작을 확인한 결과가 아니다. 실기 실행 승인이 아니다.

## 완료 상태

| 단계 | 구현 상태 | 내용 |
|---|---|---|
| P3-A | 완료 (모의 CAN) | POSITION 켜기·HOLD·받침 검사·OFF, FLOAT 양방향 전환, 잠긴 HOLD, 송신 경계, 실제 main 조립 |
| P3-B | 완료 (모의 CAN) | 공용 경로 검사, 홈·접촉·힘 빼기, STOP, 자동 반복 1회, 관절 조그, 구간 완료 후 전환 |
| P4 | 완료 (모의 CAN) | OFF/FLOAT 포인트 녹화, 비동기 검사·저장, 현재 실행에서 저장 성공한 동작의 재생 |
| P5 이후 | 구현하지 않음 | `7`과 IK는 계속 잠금 |

커밋되지 않은 인수인계 코드를 이어서 수정했다. 기존 변경을 초기화하지 않았다. 커밋·스테이징·브랜치 변경·네트워크 Git 명령은 실행하지 않았다. 실제 CAN·모터·Ubuntu를 사용하지 않았다.

## 조작 키

아래는 구현한 동작의 의미다. 예제 설정의 실기 확인값은 모두 `false`이고 치수와 측정 기록은 비어 있다. 이 상태에서 POSITION·홈·자동 반복·조그·Teach는 잠겨 있다. 모의 기하는 `tests/`의 시험 데이터에만 있다.

| 키 | 동작 |
|---|---|
| **Space** | **STOP을 가장 먼저 처리.** 이동은 기존 검사 경로에서 제동 후 HOLD. 예약·확인·검사 대기를 취소한다. 물리 E-Stop을 대신하지 않는다. |
| `1` | OFF 요청. POSITION에서는 현재 구간 → 홈 → 새 `Y` → 받침 검사 → 게인 내리기 → 정지 확인. FLOAT에서는 사람이 팔을 받침대에 놓아야 한다. |
| `2` | FLOAT 요청. OFF에서는 새 정지 응답·0 자세·정지·전압·실행 모드 확인 후 새 `Y`. POSITION에서는 FLOAT 잠금을 먼저 검사하고, 현재 구간 → 홈 → 새 `Y` → 전환. 감쇠 FLOAT 재개도 새 `Y`. |
| `3` | OFF/FLOAT에서 POSITION 진입, 새 `Y` 필요. 이동 중에는 현재 구간 후 HOLD. 잠긴 HOLD는 최신 피드백·0.3초 정지·오차 1° 이하에서 `3`과 새 `Y`로 해제. 이전 동작을 다시 시작하지 않는다. |
| `H` | 검사한 홈 경로 실행. J1 들어 올리기 → J0/J2 정렬 → 접근 자세 → −10° → 0°. 마지막 두 하강 구간 사이에는 모드 전환을 처리하지 않는다. STOP은 즉시 처리한다. |
| `4` | 새 `Y` 후 `exhibit_showcase.yaml`의 유한 반복 1회. 마지막 접근 자세에서 HOLD. 첫 이동·모든 구간·반복 연결·각 포인트의 홈 경로를 모두 검사한다. |
| `5` | 이번 실행에서 저장에 성공한 동작만 새 `Y` 후 재생. 각 포인트에서 0.5초 정지하고 마지막 포인트에서 HOLD. 자동 반복·자동 홈 없음. |
| `6` | 새 `Y` 후 관절 조그. 홈에서는 J1을 먼저 접근 자세까지 올린다. 한 번에 한 관절, 입력당 1°, 남은 거리 최대 3°. 다른 관절·반대 방향은 현재 이동이 끝난 뒤 입력한다. |
| `W/S` | 조그 J0 +/− |
| `E/D` | 조그 J1 −/+ · **J1 +는 아래쪽** |
| `R/F` | 조그 J2 +/− |
| `T` | 허용된 OFF 또는 일반/감쇠 FLOAT의 0 자세에서 녹화 시작. 0.3초 정지와 최신 피드백이 필요하다. 거부 사유가 있으면 조건을 확인하고 다시 누른다. |
| `Enter` | T 이후 최근 0.3초 표본으로 포인트 추가. 관절별 새 표본 3개 이상, 각도 범위 0.5° 이하, OFF 100ms/FLOAT 60ms 최신성·표본 간격. 한계 2° 여유·거리·홈 통로를 검사한다. 조건 미충족 입력은 예약하지 않는다. |
| `X` | 마지막 임시 포인트 삭제. 검사 실패 후에도 수정 가능. |
| `V` | 2~10개 포인트의 불변 사본을 검사하고 작업 스레드에서 저장. 직전 포인트와 한 관절 이상 1° 차이, 추가 간격 0.5초 이상. 전체 성공 전 재생 불가. |
| `Z` | 임시 포인트를 버림. 검사·저장 중에는 거부하며 취소는 STOP 사용. 이전 저장 동작은 보존. |
| `Y` | 표시된 확인에 새로 동의. 확인은 5초 후 취소, 켜기는 표시 후 0.5초부터. 시작 경고 확인에는 시간 제한 없음. 기존 P2의 Y 반복 억제도 유지한다. |
| `C` | OFF의 프로그램 fault 초기화 요청. 모터 내부 fault 해제가 아니다. |
| `Q` | 종료 요청을 기억한다. POSITION은 현재 구간 → 홈 → 새 `Y` → 받침 검사 → OFF → 종료. 검사·전환 실패 시 HOLD를 유지한다. 확인 만료 후 `Q` 또는 `1`로 다시 요청한다. |
| `7` | P5 IK용, 계속 잠금. |

`T/Enter/X/V/Z`는 키를 길게 누른 입력을 새 동작으로 반복 처리하지 않도록 650ms의 조용한 간격을 사용한다. 녹화기의 포인트 추가 최소 간격 500ms 검사도 별도로 유지한다. 임시 포인트가 남아 있으면 저장하거나 버린 뒤 POSITION으로 넘어간다. STOP·fault·단계 변경·피드백 유실·종료가 자동 저장을 일으키지 않는다.

**0 자세에서도 받침대가 없으면 팔이 떨어질 수 있다. OFF 녹화 중에는 운영자가 팔을 계속 받쳐야 한다.** 입력 단절 시 자동 홈을 하지 않고 잠긴 HOLD를 유지한다. 새 키를 받을 수 없으므로, 5초 이후의 새 SIGTERM만 P2와 같은 지지 확인 정지로 처리한다.

## 구조와 송신·저장 경계

- `apps/main.cpp`: 시작 설정과 컴포넌트 조립, 단계별 호출. 같은 main을 Mac의 모의 CAN CLI에서 빌드·실행한다.
- `runtime/position_mode.cpp`, `position_motion.cpp`, `teach_mode.cpp`: 상태·예약·확인·이상 처리. `MotorSession`만 켜기·끄기와 실제 송신을 수행하고, 배치 결과를 반환한다. 새 `friend`는 추가하지 않았다.
- `safety/path_checker`: 시작 시 만든 작업 스레드와 크기가 정해진 요청/결과. 식별값·출발 q_d·요청 번호를 대조하고 취소되거나 늦은 결과를 폐기한다. `StandGuard::HomePlanner`만 받침대 예외가 있는 들어 올리기를 만든다. 접근 자세 경계의 조그도 일반 거리 검사를 통과해야 한다.
- `sources/motion_source`, `control/joint_trajectory`, `joint_jog`: 자동 반복·홈·재생이 같은 5차 궤적과 STOP을 사용한다. 세 관절 모두 송신한 주기에만 시간을 확정한다. Teach 전용 제동 코드는 없다.
- `control/position_wire`: 명령한 값과 실제 16비트 해석값을 구분한다. 오래된 피드백으로 HOLD를 재송신할 때도 명령 원본을 유지한다. 허용 명령 자체와 실제 프레임을 모두 검사한다. Kp/Kd의 단계 범위·구동 토크 두 식·q_d 변화·속도·중력 한도를 유지한다.
- `teach/point_recorder`: T 이후 표본만 저장한다. OFF Type 17과 FLOAT Type 2를 섞지 않는다. 표본 이력과 포인트 개수는 고정 크기다.
- `teach/clip_storage`: 경로 검사 → 같은 폴더의 새 임시 파일 → 쓰기/fsync/닫기 → 읽기 비교 → `link()`로 기존 이름을 덮어쓰지 않고 게시 → 폴더 fsync. 어떤 단계라도 실패하면 재생 등록하지 않는다. STOP 뒤 늦은 성공도 등록하지 않는다. 저장 예정 경로와 상태를 표시한다. 파일 저장을 기다리며 제어 루프나 종료를 막지 않는다.
- 저장 파일은 버전·생성 시각·관절 순서·rad/base_link·구성 식별값·포인트별 단계/피드백 종류/시각을 담는다. 토크·게인 제어값·개인정보는 담지 않는다. 재시작 시 자동으로 불러오거나 재생하지 않는다. 기존 `logs/` ignore 규칙이 `logs/teach/`도 제외한다.
- 시작 시 모델·한계가 동일한 FLOAT/POSITION은 이미 계산한 보수적 중력 범위 결과를 공유한다. 격자·여유·한도는 바꾸지 않았다. 켠 뒤 모델 생성·파일 읽기/쓰기·긴 경로 검사를 제어 루프에서 하지 않는다.

## H-1~H-10 수정 전후

각 H 항목은 실패하는 시험으로 확인한 뒤 수정했다. H-1의 첫 시험은 종료까지 기다리지 않아 놓쳤고, 종료까지 관찰하도록 바로잡은 재현 시험에서 실패를 확인한 후 고쳤다. 원본 결과는 빌드 폴더의 `h-before.log`, `h-before2.log`, 이후 시험 로그에 남아 있다.

| 항목 | 수정과 결과 |
|---|---|
| H-1 | 게인 내리기 시작 시 기준 q를 고정. OFF 2°·FLOAT 1° 이동 시 Restore. 마지막 0 명령에서도 새 최신 피드백을 검사. 양방향·세 관절 회귀 및 마지막 0 단계 시험 통과. |
| H-2 | 실제 해석값과 명령 원본을 따로 저장. 80/120/200/280ms 피드백 끊김에서도 세 축 HOLD. 유실 시 잠금. 250ms 지연 뒤 Restore는 관절별 새 Type 2 3회 전에는 진행하지 않음. 통과. |
| H-3 | `PositionDeviation`을 실행 배치에 연결. 2.5° 연속 3개·3° 초과·속도 제한 연속 3회. 중복 피드백과 오래된 피드백에 의한 속도 감소를 중복 집계하지 않음. 1회 힘 빼기 후 잠금. 통과. |
| H-4 | e_cap으로 옮긴 목표는 세 축 전송 성공 후 새 목표로 저장. 힘 빼기도 이미 제한한 목표에서 시작해 예전 목표로 되당기지 않음. 통과. |
| H-5 | 받침 검사 실패 같은 주기에 Restore 앵커를 다시 잡고 첫 명령 3개를 보냄. 통과. |
| H-6 | 실제 잠금 상태로 새 동작 차단. 조건부 새 3/Y 해제와 EOF 뒤 5초 전후 SIGTERM 시험 통과. 전압·온도 제한과 추종/입력 잠금을 분리. |
| H-7 | 종료 요청을 램프·Restore·확인 만료·FLOAT 진입 취소 후에도 보존. Restore 이후 새 받침 확인, 확인 없는 끄기 금지. 만료된 확인은 자동 재생성하지 않음. 통과. |
| H-8 | 32V/60°C/1초 확인 불가의 제한·안내, 35V E-Stop 안내. 전압 회복은 31.5V 미만 1초 확인. 이 이유만으로 즉시 전원 차단하지 않음. 통과. |
| H-9 | 홈 통로 들어 올리기의 정지한 J0/J2만 소프트 한계 안으로 검사. J1 끝점과 일반 경로의 2° 여유 유지. J0/J2 ±3°, J2 −2.5°, J1 ±3° 포함 시험 통과. |
| H-10 | 누락·map/sequence/스칼라 오류에서도 안전한 자식 조회로 모든 이유 수집. null 문자열로 측정 기록을 통과시키던 추가 오류도 수정. 실기/모의 해석기 경계 시험 통과. |

## 코드 검토에서 찾은 1~9번

| 항목 | 수정·확인 |
|---|---|
| 1 미전송 성공 처리 | Supervised의 TargetClamped를 FLOAT/하강 전송 성공으로 집계하지 않는다. HAL 무전송 시험과 기존 정책 회귀 통과. |
| 2 POSITION만 허용 | POSITION 로그 생성과 공통 보호 설정을 연결. FLOAT setup=null에서 켜기→HOLD→하강→새 지지 확인→OFF 모의 시험 통과. |
| 3 긴 지연 회복 | 백로그 폐기 후 관절별 새 Type 2 3회. Restore의 1/2회 동결·3회 재개 시험 통과. |
| 4 중력 한도 | 제한 토크 유지·경고·제동·새 동작 차단. 즉시 끄지 않는 시험 통과. |
| 5 재진입 | FLOAT/하강 실제 송신 시 이전 POSITION 이력 폐기. FLOAT→POSITION→FLOAT→POSITION 반복 시험 통과. |
| 6 α=0 모델 오류 | 전체 게인이 아니어도 보상 전이면 바로 전체 정지. 시험 통과. |
| 7 Restore 완료 | 세 축 실제 송신 성공과 설정 게인·α=1 배치 확정이 필요. 일부 전송·지연·STOP·Q 조합 시험 통과. |
| 8 Kp/허용 명령 | 단계별 Kp 범위와 허용 명령 자체의 유한성·한도·정지 속도를 검사. 16비트 오차 허용을 잘못된 명령의 허용으로 쓰지 않는다. 시험 통과. |
| 9 검사 시간 | 공용 작업 스레드, 고정 크기 우편함, 취소 세대·요청 ID. 저장도 별도 작업 스레드. 느린 디스크·취소된 늦은 결과 시험 통과. |

## 명세 시험 ID 대조

각 시험은 Mac의 가짜 시간·모의 CAN·실제 인코딩 프레임을 사용한다. 아래 표는 무엇을 확인한 시험인지 연결한 것이며 실기 검증을 의미하지 않는다.

| 명세 ID | 시험 | 결과 |
|---|---|---|
| P3-C1 | `position_config_production_test`, `position_config_simulation_test`, `position_controller_test`, `p3_session_test` H-10 | 통과 |
| P3-E1 | `p3_session_test`, `p3_safety_edges_test` 모델/보상 전 중단, `p2_float_test` P3-E1 | 통과 |
| P3-T1 | `p3_safety_edges_test` 재진입, `position_controller_test` 관절별 Kd, `p3_session_test` H-1/2, `p2_float_test` P3-W1 | 통과 |
| P3-T2 | `p3_motion_test` 자동 홈/OFF, `p4_teach_test` 재생/STOP, `p34_cli_test` | 통과 |
| P3-G1 | `stand_guard_test` 촘촘한 표본과 비교·계산 한도, `p3_motion_test` 경로 검사 | 통과 |
| P3-G2 | `stand_guard_test`, `p3_motion_test` 후보 경로·홈·위험한 중간점·테이블 | 통과 |
| P3-H1 | `p3_motion_test`, `p3_session_test` H-9, `stand_guard_test`, `p34_cli_test` | 통과 |
| P3-H2 | `p3_physics_test` 18개 조합 × 무접촉/−1°/−15° 접촉, 1회 힘 빼기 | 통과 |
| P3-S1 | `position_controller_test` 모든 궤적 시각의 제동·3.52°/0.40s/가속도, `p3_motion_test`, `p4_teach_test`, `p34_cli_test` | 통과 |
| P3-F1 | `p3_session_test` 지연, `p3_safety_edges_test` 회복/일부 전송/모델/전압, `p3_motion_test` 짧은 무작위, P2 기존 fault 시험 | 통과 |
| P3-F2 | `position_controller_test` 두 토크 식·속도 제한·중복 집계, `p3_session_test` 추종/목표 기억, `p3_safety_edges_test` 잠금 해제 | 통과 |
| P3-O1 | `p3_physics_test` 18개 조합 × 받침 없음/0°/0.3° 낮음/0.5° 높음/1° 낮음, `p3_safety_edges_test` | 통과 |
| P3-J1 | `p3_motion_test` 관절 조그·매 주기 남은 3°·다른 관절 거부·취소, `p34_cli_test` | 통과 |
| P3-W1 | `position_controller_test`, `p3_safety_edges_test` 허용 명령·Kp, `p2_float_test` P3-W1, `motor_driver_safety_test` Supervised | 통과 |
| P3-Q1 | `p3_session_test` H-6/7, `p3_safety_edges_test` EOF/5초 SIGTERM/만료/Restore/진입 취소, `p34_cli_test` | 통과 |
| P4-R1 | `p4_teach_test` T 전/표본 종류/시간/최신성/움직임/개수 경계, `p34_cli_test` FLOAT 녹화 | 통과 |
| P4-R2 | `p4_teach_test` 2~10개·반복·삭제·폐기·미저장 진입 거부, 공통 키 파서와 STOP 우선 시험 | 통과 |
| P4-R3 | `p4_teach_test` 쓰기/fsync/닫기/읽기 비교/이름/폴더 fsync 실패·동명·취소·느린 디스크, `p34_cli_test` | 통과 |
| P4-P1 | `p4_teach_test` 전체 검사·식별값 변경 거부, 공용 `p3_motion_test` 경로/취소, `p34_cli_test` | 통과 |
| P4-P2 | `p4_teach_test` 순서·최종 HOLD·공통 STOP·자동 반복 없음, `p34_cli_test` | 통과 |
| P34-A1 | `p2_structure_equivalence_test` 기준 해시 유지, `p34_policy_equivalence_test`, P0~P2 전체 | 통과 |
계획 8장의 P4 녹화 시험 8개도 각각 `p4_teach_test`의 T 전 입력 / 반복·개수 / 표본 조건 / 중단 시 자동 저장 금지 / 이전 동작 보존 / 전체 저장 성공 후 등록 / 순서와 마지막 HOLD / 공통 제동 및 전환 시험에 대응한다. PTY에서는 FLOAT → T → Enter 2회 → V → 3/Y → 5/Y → STOP → 6/Y → 조그 → 4/Y → STOP → Q → 홈/Y → OFF/종료를 확인한다. OFF Type 17 녹화→저장→재생은 C++ 모의 실행 시험으로 별도 확인한다.

## 최종 빌드·반복·ASan·UBSan

### Pinocchio ON

최종 Debug 전체 **28/28 통과** (`complete-on.log`). P1/P2/P3/P4 CLI가 모두 포함되어 있다.

### Pinocchio OFF

최종 Debug 전체 **27/27 통과** (`complete-off.log`). Pinocchio가 없으면 실기용 POSITION/FLOAT은 잠기며 모의 모델 단위 시험은 계속 실행된다.

### 반복 시험

ON/OFF 각각 `p1_cli_test`, `p2_cli_test`, `p34_cli_test`, `p2_float_test`, `p3_motion_test`, `stand_guard_test`를 **각 3회**, 모드별 총 18회 실행해 전부 통과했다 (`complete-repeat-on.log`, `complete-repeat-off.log`). 시작값은 아래와 같다.

### ASan

새 `sanitizers/` ON 빌드에서 AddressSanitizer와 UBSan을 동시에 계측해 **28/28 통과**했다 (`complete-sanitizers.log`). 최종 LastTest.log에 AddressSanitizer 오류 보고가 없다.

### UBSan

같은 통합 계측 실행에서 **28/28 통과**, 최종 LastTest.log에 undefined behavior 보고가 없다. 외부에서 제공된 Pinocchio/yaml-cpp 바이너리를 별도로 계측 재빌드한 것은 아니다. 최종 세 빌드의 컴파일 로그에 예상하지 못한 경고·오류가 없다.

### 파일 상태

HEAD `22c49ab6afafb6de4f4662d97e8b2a3e110a6555`, 스테이징 0개. 실제 YAML 두 개와 P2 비교 기준 파일은 인수인계 백업과 동일하다. `raven_main.yaml` 미생성, diff 공백 오류 0개, 새 파일 줄 끝 공백 0개, 새 pycache 0개, build 밖 iCloud 충돌 사본 0개, 새 friend 0개. 세부 증거는 `integrity.json`과 `changes-manifest.txt`에 있다.

빌드·시험·로그 루트: `/tmp/raven-codex.j3e7zgv3`

- `on/`, `off/`: Pinocchio ON/OFF Debug 빌드. 두 목록 모두 `p1_cli_test`, `p2_cli_test`, `p34_cli_test` 포함.
- `sanitizers/`: 새 폴더에 `-fsanitize=address,undefined -fno-omit-frame-pointer`를 사용한 ON 빌드.
- `complete-on.log`, `complete-repeat-on.log`, `complete-off.log`, `complete-repeat-off.log`, `complete-sanitizers.log`가 최종 코드의 결과다. 이전 로그는 중간 실패·재시험 기록으로 보존했다.
- 무작위 시작값: 기존 P2 `0x521122`부터 8개, 받침대 거리 `20261202`, 새 P3 `20261202`(6×60주기). CPU 부하 시험이나 긴 무작위 시험은 하지 않았다.

## 중간 실패와 수정

- 기준 ON 19/19 통과 후 H 회귀를 추가해 기존 시험이 놓친 실패들을 재현했다.
- `position_mode` 분리 중 private 접근/누락 include 등의 컴파일 오류를 고쳤다. 새 friend 대신 MotorSession의 읽기 전용 경계를 사용했다.
- 설정 확장 시험에서 YAML null이 문자열로 읽혀 누락된 측정 기록이 수집되지 않는 문제를 고쳤다.
- 녹화 표본 시험의 300ms 경계 시점과 자동 반복 시험의 전체 소요시간 계산을 명세의 실제 식에 맞췄다. 안전 시간·속도·기대 동작을 완화하지 않았다.
- 받침대가 갑자기 0.5° 위로 생기는 시험과 처음부터 0.5° 높은 받침대를 구분해 물리 시험 초기 조건을 바로잡았다. 후자의 명세 기대값은 그대로 유지했다.
- PTY에서 상태 안내가 매 주기 HOLD 문구로 덮이는 문제와 Restore 뒤 종료 확인이 사라지는 문제를 수정했다. 종료 시 PTY 시험은 출력을 읽으며 최종 안내를 확인한다.
- 첫 OFF PTY의 T 입력은 정상 100ms 요청 주기의 지터로 0.3초 정지/최신성 조건을 만족하지 않아 거부됐다. 기준을 늘리지 않았다. 최종 PTY 녹화 흐름은 허용된 FLOAT에서 확인했고, OFF Type 17 녹화는 가짜 시각 시험에서 별도 확인했다. 실제 OFF의 T 시작이 거부되면 표시된 최신성·정지 조건을 먼저 확인해야 한다. 실제 요청 주기를 포함한 실기 설정은 이번에 바꾸지 않았다.
- ASan/UBSan 첫 전체 시험은 p34 시작 안내가 3초 안에 나오지 않아 실패했다. 동일한 중력 범위 검사를 이중 계산하던 것을 동일 모델/한계의 검증 결과 공유로 고쳤으며, 시험 제한시간과 중력 격자는 유지했다.
- 조그의 접근 자세 경계가 통로로 계속 차단되던 문제를 고쳤다. 접근 자세에서도 일반 거리 검사를 적용한다. 총 이동량과 남은 거리를 구분해 매 주기 남은 3° 한도를 직접 시험한다.
- 허용 명령 자체가 잘못됐을 때 16비트 비교 오차로 통과하지 않도록 송신 직전 검사도 보강했다.
- 일부 관절만 지연된 경우 다른 최신 관절의 e_cap/추종/구동 토크 검사를 건너뛰던 조합을 실패 시험으로 확인한 후 고쳤다. 지연 관절의 토크 고정과 전체 제동은 유지하고 최신 관절만 새 측정값으로 검사한다. Restore의 게인이 아직 부분 값인 동안에도 추종 검사를 유지하는 실패/수정 시험을 추가했다.
- 계획 4장의 저장 상태를 대조해, 녹화 중 경로 검사 실패는 녹화로 돌아가고 파일 쓰기 실패/중단은 중단 상태에 남도록 구분했다. 저장 중 Z는 거부하고 STOP만 등록을 취소한다.

## P34-A1과 변경 파일

P2 기준 해시는 변경하지 않았다. FLOAT과 Supervised의 동일 입력 비교에서 **15,053,410바이트가 일치**했다. 변환비가 1이 아닌 기존 FLOAT 사례는 POSITION 잠금 범위 밖이므로 기존 FLOAT 정책을 유지한다. 기존 앱의 기본 정책과 프레임은 기존 회귀 시험을 유지한다. 새 POSITION 화면과 CSV 열은 별도 기능이며 기존 CSV 열의 순서와 의미를 유지한 뒤 새 열을 붙였다.

새 CSV에는 송신 후 세부 상태·소스·구간·예약·잠금·제동 r·검사 거리 하한·경로 유효 여부, 관절별 요청/실제 q_d·ω_d·Kp·Kd·τ_ff, 오차·구동 토크 두 식·속도 제한 여부를 기록한다. 소스는 0 HOLD, 1 홈, 2 자동 반복, 3 재생, 4 조그, 5 힘 빼기, 6 들어 올리기다. `path_certified`가 거짓인 동안 거리 값은 현재 미검사 목표의 거리 보장을 의미하지 않는다. 홈 통로의 거리 하한은 면제되지 않은 보호 대상(테이블)에 대한 값이다.

주요 변경 파일 그룹:

- 설정·조립: `CMakeLists.txt`, `apps/main.cpp`, `config/raven_main.example.yaml`, `config/demos/exhibit_showcase.yaml`, `config/position_setup`, `config/raven_main_config`.
- 제어·보호: `control/position_controller`, `position_ramp`, `position_wire`, `joint_trajectory`, `joint_jog`, `safety/stand_guard`, `path_checker`, `sources/motion_source`.
- 실행·입력·로그: `runtime/position_mode`, `position_motion`, `position_session`, `teach_mode`, 기존 runtime 연결 파일, `input/keyboard_input`, `operator_event`, `logging/control_log`.
- Teach: `teach/point_recorder`, `clip_storage`.
- 시험: `position_config_test.cpp`, `position_controller_test.cpp`, `stand_guard_test.cpp`, `p3_session_test.cpp`, `p3_safety_edges_test.cpp`, `p3_motion_test.cpp`, `p3_physics_test.cpp`, `p4_teach_test.cpp`, `p34_cli_test.py`, `p34_mock_can_interface.cpp`, `p34_trace_compare.py`, 기존 P2/HAL 시험 확장.

전체 변경 파일 목록은 빌드 루트의 `changes-manifest.txt`에 남긴다. 인수인계 시 이미 존재한 변경도 포함한다.

## 보존·잠금·미확인

- 실제 `config/motor_config.yaml`·`joint_limits.yaml`은 인수인계 백업과 바이트 단위로 같다. `config/raven_main.yaml`은 생성하지 않았다.
- 실기 확인값·출처·측정 기록을 코드가 대신 채우지 않는다. `simulation`은 별도 모의 라이브러리/CLI만 허용하고 실기 해석기는 거부한다. 환경 변수·실행 인자로 이 잠금을 푸는 기능은 없다.
- Type 18, Type 4 Byte 0=1, CAN 워치독 설정을 추가하지 않았다. 기존 백업과 남은 모의 프로세스/기존 잠금 파일은 삭제·종료하지 않았다.
- HEAD와 스테이징 상태, diff 공백, 새 파일 공백, 새 pycache, iCloud 충돌 사본은 최종 확인 표에 기록한다.
- P2의 **변환비가 1이 아닐 때 Kd를 변환하지 않는 문제는 미해결**이다. 별도 수정 전까지 그런 설정에서 FLOAT을 풀지 않는다.
- Ubuntu/SocketCAN, 실제 모터 정지 응답·이전 목표, 영점·부호·실제 가동 범위, 받침대/테이블/링크 실측, 홈 통로 손 끼임, 중력 보상 부호·크기(PROBLEM-001), 전압/회생, 접촉력·정지 시간·하강 속도는 확인하지 않았다. 실기 잠금 해제와 단계별 시험에는 별도 승인이 필요하다.
- 최종 소프트웨어 결과가 통과해도 **로봇 엔지니어 안전 리뷰 전**이다.
