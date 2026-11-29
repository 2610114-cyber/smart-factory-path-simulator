import streamlit as st
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import math

# 페이지 기본 설정
st.set_page_config(page_title="스마트 팩토리 로봇 동선 최적화 테스트베드", layout="wide")

# 한글 폰트 깨짐 방지 (Streamlit Cloud 리눅스 환경 대응)
plt.rcParams['axes.unicode_minus'] = False

st.title("🏭 Smart Factory: 자유 경로 로봇 동선 최적화 테스트베드")
st.markdown("""
**공통수학2 [도형의 방정식]** 기반 기하학적 장애물 회피 및 최소 안전거리 경로 시뮬레이터  
*(국어 칼럼 '휴머노이드 로봇 현장 투입' & R&E 가상환경 테스트베드 연계 탐구)*
""")

# ---------------------------------------------------------
# 1. 사이드바: 공장 환경 및 객체 크기 파라미터 설정
# ---------------------------------------------------------
st.sidebar.header("⚙️ 1. 시나리오(Case) 선택")
case = st.sidebar.selectbox(
    "탐구 단계 선택",
    [
        "Case 1: 정지한 작업자 1명 (단일 원 회피)",
        "Case 2: 컨베이어 벨트 + 다중 장애물 (직선 경계 + 원 2개)",
        "Case 3: 좁은 통로의 두 작업자 (두 원의 위치 관계)",
        "Case 4: 이동하는 작업자 (도형의 평행이동 & 시간 변수 t)"
    ]
)

st.sidebar.header("📏 2. 객체 크기 및 안전 반경 (Minkowski Sum)")
robot_r = st.sidebar.slider("로봇 반지름 (m)", 0.2, 1.5, 0.5, 0.1)
worker_r = st.sidebar.slider("작업자/설비 반지름 (m)", 0.3, 1.5, 0.8, 0.1)
safety_margin = st.sidebar.slider("추가 안전 여유 거리 (m)", 0.0, 1.5, 0.7, 0.1)

# 유효 안전 반경 R = 로봇 반지름 + 작업자 반지름 + 안전 여유 거리
R = round(robot_r + worker_r + safety_margin, 2)
st.sidebar.info(f"💡 **통합 안전 반경 ($R$):** `{R} m`\n\n(로봇 {robot_r} + 작업자 {worker_r} + 여유 {safety_margin})")

st.sidebar.header("📍 3. 로봇 출발점(A) & 목표점(B)")
col_a1, col_a2 = st.sidebar.columns(2)
ax_pos = col_a1.number_input("출발 A (x)", 0.0, 18.0, 1.0, 1.0)
ay_pos = col_a2.number_input("출발 A (y)", 0.0, 18.0, 1.0, 1.0)

col_b1, col_b2 = st.sidebar.columns(2)
bx_pos = col_b1.number_input("목표 B (x)", 2.0, 20.0, 17.0, 1.0)
by_pos = col_b2.number_input("목표 B (y)", 2.0, 20.0, 13.0, 1.0)

# ---------------------------------------------------------
# 2. 수학적 계산 함수 (공통수학2 공식 구현)
# ---------------------------------------------------------
def point_to_line_dist(px, py, x1, y1, x2, y2):
    """점 (px, py)와 두 점 (x1, y1), (x2, y2)를 잇는 직선 사이의 거리 d"""
    A = y2 - y1
    B = -(x2 - x1)
    C = (x2 - x1) * y1 - (y2 - y1) * x1
    denom = math.hypot(A, B)
    if denom == 0:
        return math.hypot(px - x1, py - y1)
    return abs(A * px + B * py + C) / denom

def get_tangent_waypoints(x1, y1, x2, y2, cx, cy, r):
    """원 밖의 두 점에서 원에 그은 접선 기반 위쪽/아래쪽 우회 경유점 계산"""
    dx, dy = x2 - x1, y2 - y1
    length = math.hypot(dx, dy)
    if length == 0:
        return None, None
    # 진행 방향의 수직 단위벡터
    nx, ny = -dy / length, dx / length
    # 원의 중심에서 수직 방향으로 r + 0.1m 만큼 띄운 두 후보 경유점
    offset = r + 0.15
    wp_up = (cx + nx * offset, cy + ny * offset)
    wp_down = (cx - nx * offset, cy - ny * offset)
    return wp_up, wp_down

# ---------------------------------------------------------
# 3. 케이스별 변수 설정 및 연산
# ---------------------------------------------------------
st.sidebar.header("🎛️ 4. 케이스별 장애물·설비 설정")

fig, ax = plt.subplots(figsize=(8, 8))
ax.set_xlim(0, 20)
ax.set_ylim(0, 20)
ax.set_xticks(range(0, 21, 2))
ax.set_yticks(range(0, 21, 2))
ax.grid(True, linestyle='--', alpha=0.5)
ax.set_xlabel("Factory X-axis (m)")
ax.set_ylabel("Factory Y-axis (m)")
ax.set_aspect('equal')

# 직선 경로 기본 거리
direct_dist = math.hypot(bx_pos - ax_pos, by_pos - ay_pos)
final_path_x = [ax_pos, bx_pos]
final_path_y = [ay_pos, by_pos]
total_dist = direct_dist
status_msg = ""
math_log = []

if case == "Case 1: 정지한 작업자 1명 (단일 원 회피)":
    c1x = st.sidebar.slider("작업자 C1 X좌표", 2.0, 18.0, 9.0, 0.5)
    c1y = st.sidebar.slider("작업자 C1 Y좌표", 2.0, 18.0, 7.0, 0.5)
    
    d = point_to_line_dist(c1x, c1y, ax_pos, ay_pos, bx_pos, by_pos)
    math_log.append(f"- **직선 경로 AB 방정식:** $({by_pos - ay_pos:.1f})x - ({bx_pos - ax_pos:.1f})y + {(bx_pos - ax_pos)*ay_pos - (by_pos - ay_pos)*ax_pos:.1f} = 0$")
    math_log.append(f"- **중심 C1({c1x}, {c1y})과 직선 사이 거리 ($d$):** `{d:.2f} m`")
    math_log.append(f"- **통합 안전 반경 ($R$):** `{R:.2f} m`")
    
    # 시각화: 작업자 실제 크기 + 안전 반경 원
    ax.add_patch(patches.Circle((c1x, c1y), R, color='red', alpha=0.15, label='Safety Zone (R)'))
    ax.add_patch(patches.Circle((c1x, c1y), R, fill=False, edgecolor='red', linestyle='--'))
    ax.add_patch(patches.Circle((c1x, c1y), worker_r, color='orange', label='Worker (Actual Size)'))
    ax.text(c1x, c1y, "C1", ha='center', va='center', fontweight='bold')
    
    if d < R:
        status_msg = f"⚠️ **충돌 감지 ($d = {d:.2f} < R = {R}$):** 직진 시 안전거리 침범! 접선 기반 우회 경로를 생성합니다."
        wp_up, wp_down = get_tangent_waypoints(ax_pos, ay_pos, bx_pos, by_pos, c1x, c1y, R)
        dist_up = math.hypot(wp_up[0]-ax_pos, wp_up[1]-ay_pos) + math.hypot(bx_pos-wp_up[0], by_pos-wp_up[1])
        dist_down = math.hypot(wp_down[0]-ax_pos, wp_down[1]-ay_pos) + math.hypot(bx_pos-wp_down[0], by_pos-wp_down[1])
        
        best_wp = wp_up if dist_up <= dist_down else wp_down
        total_dist = min(dist_up, dist_down)
        final_path_x = [ax_pos, best_wp[0], bx_pos]
        final_path_y = [ay_pos, best_wp[1], by_pos]
        ax.plot(best_wp[0], best_wp[1], 'go', markersize=8, label='Waypoint (P)')
        math_log.append(f"- **선택된 최적 경유점 P:** `({best_wp[0]:.2f}, {best_wp[1]:.2f})`")
    else:
        status_msg = f"✅ **안전 통과 ($d = {d:.2f} \ge R = {R}$):** 장애물 간섭 없이 최단 직선 주행 가능!"

elif case == "Case 2: 컨베이어 벨트 + 다중 장애물 (직선 경계 + 원 2개)":
    conv_y = st.sidebar.slider("상단 컨베이어 벨트 Y 경계 (m)", 10.0, 19.0, 14.0, 0.5)
    conv_height = 20.0 - conv_y
    c1x = st.sidebar.slider("작업자 C1 X좌표", 2.0, 18.0, 7.0, 0.5)
    c1y = st.sidebar.slider("작업자 C1 Y좌표", 2.0, 18.0, 6.0, 0.5)
    c2x = st.sidebar.slider("적재함 C2 X좌표", 2.0, 18.0, 12.0, 0.5)
    c2y = st.sidebar.slider("적재함 C2 Y좌표", 2.0, 18.0, 10.0, 0.5)
    
    # 컨베이어 벨트 영역 그리기
    ax.add_patch(patches.Rectangle((0, conv_y), 20, conv_height, color='gray', alpha=0.4, label='Conveyor Belt Area'))
    ax.axhline(conv_y, color='black', linewidth=2)
    ax.text(10, conv_y + conv_height/2, f"Conveyor Belt (y >= {conv_y}, Width: {conv_height}m)", ha='center', va='center', fontweight='bold')
    
    for idx, (cx, cy, lbl) in enumerate([(c1x, c1y, "C1"), (c2x, c2y, "C2")]):
        ax.add_patch(patches.Circle((cx, cy), R, color='red', alpha=0.15))
        ax.add_patch(patches.Circle((cx, cy), R, fill=False, edgecolor='red', linestyle='--'))
        ax.add_patch(patches.Circle((cx, cy), worker_r, color='orange'))
        ax.text(cx, cy, lbl, ha='center', va='center', fontweight='bold')

    d1 = point_to_line_dist(c1x, c1y, ax_pos, ay_pos, bx_pos, by_pos)
    d2 = point_to_line_dist(c2x, c2y, ax_pos, ay_pos, bx_pos, by_pos)
    math_log.append(f"- **직선 경로와 C1 거리:** `{d1:.2f} m` / **C2 거리:** `{d2:.2f} m` (안전반경 `R = {R} m`)")
    math_log.append(f"- **컨베이어 벨트 허용 영역 부등식:** $y < {conv_y - robot_r:.2f}$ (로봇 반지름 고려)")

    if d1 < R or d2 < R:
        # 위쪽 우회 후보와 아래쪽 우회 후보 계산
        wp1_up, wp1_down = get_tangent_waypoints(ax_pos, ay_pos, bx_pos, by_pos, c1x, c1y, R)
        wp2_up, wp2_down = get_tangent_waypoints(ax_pos, ay_pos, bx_pos, by_pos, c2x, c2y, R)
        
        max_up_y = max(wp1_up[1], wp2_up[1])
        # 상단 우회 시 컨베이어 벨트 침범 여부 확인
        if max_up_y >= conv_y - robot_r:
            status_msg = f"⚠️ **다중 충돌 + 컨베이어 경계 초과 ($y={max_up_y:.2f} \ge {conv_y - robot_r:.2f}$):** 상단 우회 불가! 하단 접선 경로로 전환합니다."
            final_path_x = [ax_pos, wp1_down[0], wp2_down[0], bx_pos]
            final_path_y = [ay_pos, wp1_down[1], wp2_down[1], by_pos]
        else:
            status_msg = f"⚠️ **다중 장애물 회피:** 컨베이어 경계 내 상단 다중 경유점 경로를 생성합니다."
            final_path_x = [ax_pos, wp1_up[0], wp2_up[0], bx_pos]
            final_path_y = [ay_pos, wp1_up[1], wp2_up[1], by_pos]
        
        total_dist = sum(math.hypot(final_path_x[i+1]-final_path_x[i], final_path_y[i+1]-final_path_y[i]) for i in range(len(final_path_x)-1))
        ax.plot(final_path_x[1:-1], final_path_y[1:-1], 'go', markersize=8, label='Waypoints')
    else:
        status_msg = "✅ **안전 통과:** 모든 장애물 및 컨베이어 경계와 충돌하지 않습니다."

elif case == "Case 3: 좁은 통로의 두 작업자 (두 원의 위치 관계)":
    c1x = st.sidebar.slider("작업자 C1 X좌표", 2.0, 18.0, 8.0, 0.5)
    c1y = st.sidebar.slider("작업자 C1 Y좌표", 2.0, 18.0, 9.0, 0.5)
    c2x = st.sidebar.slider("작업자 C2 X좌표", 2.0, 18.0, 10.5, 0.5)
    c2y = st.sidebar.slider("작업자 C2 Y좌표", 2.0, 18.0, 5.5, 0.5)
    
    center_dist = math.hypot(c2x - c1x, c2y - c1y)
    gap = center_dist - 2 * R
    
    for cx, cy, lbl in [(c1x, c1y, "C1"), (c2x, c2y, "C2")]:
        ax.add_patch(patches.Circle((cx, cy), R, color='red', alpha=0.15))
        ax.add_patch(patches.Circle((cx, cy), R, fill=False, edgecolor='red', linestyle='--'))
        ax.add_patch(patches.Circle((cx, cy), worker_r, color='orange'))
        ax.text(cx, cy, lbl, ha='center', va='center', fontweight='bold')
        
    math_log.append(f"- **두 원의 중심거리 ($d$):** `{center_dist:.2f} m`")
    math_log.append(f"- **두 안전 반경의 합 ($2R$):** `{2*R:.2f} m`")
    
    if center_dist > 2 * R:
        mid_x, mid_y = (c1x + c2x) / 2, (c1y + c2y) / 2
        status_msg = f"✅ **통로 통과 가능 ($d = {center_dist:.2f} > 2R = {2*R:.2f}$):** 두 원이 만나지 않으므로 여유 틈(`{gap:.2f} m`) 사이 중점(공통내접선 영역)을 통과합니다."
        final_path_x = [ax_pos, mid_x, bx_pos]
        final_path_y = [ay_pos, mid_y, by_pos]
        ax.plot(mid_x, mid_y, 'go', markersize=8, label='Midpoint Gate')
    else:
        status_msg = f"🚫 **통로 폐쇄 ($d = {center_dist:.2f} \le 2R = {2*R:.2f}$):** 두 안전 영역이 겹쳐 사이 통과 불가! 외곽으로 크게 우회합니다."
        wp1_up, _ = get_tangent_waypoints(ax_pos, ay_pos, bx_pos, by_pos, c1x, c1y, R)
        final_path_x = [ax_pos, wp1_up[0], bx_pos]
        final_path_y = [ay_pos, wp1_up[1], by_pos]
        ax.plot(wp1_up[0], wp1_up[1], 'go', markersize=8, label='Outer Waypoint')
        
    total_dist = sum(math.hypot(final_path_x[i+1]-final_path_x[i], final_path_y[i+1]-final_path_y[i]) for i in range(len(final_path_x)-1))

elif case == "Case 4: 이동하는 작업자 (도형의 평행이동 & 시간 변수 t)":
    t = st.sidebar.slider("경과 시간 t (초)", 0.0, 10.0, 3.0, 0.5)
    init_x, init_y = 13.0, 2.0
    vx, vy = -1.0, 1.0  # 초당 x축 -1m, y축 +1m 평행이동
    
    curr_cx = init_x + vx * t
    curr_cy = init_y + vy * t
    
    # 초기 위치(점선) 및 t초 후 평행이동 위치(실선) 표시
    ax.add_patch(patches.Circle((init_x, init_y), R, fill=False, edgecolor='gray', linestyle=':', label='Initial Safety Zone (t=0)'))
    ax.add_patch(patches.Circle((curr_cx, curr_cy), R, color='red', alpha=0.2, label=f'Moved Safety Zone (t={t}s)'))
    ax.add_patch(patches.Circle((curr_cx, curr_cy), worker_r, color='orange'))
    ax.arrow(init_x, init_y, vx*t, vy*t, head_width=0.4, color='purple', length_includes_head=True)
    ax.text(curr_cx, curr_cy, f"C1(t={t})", ha='center', va='center', fontweight='bold')
    
    d = point_to_line_dist(curr_cx, curr_cy, ax_pos, ay_pos, bx_pos, by_pos)
    math_log.append(f"- **평행이동 방정식 ($t={t}\text{{초}}$):** $(x - ({init_x} {vx:+.1f}t))^2 + (y - ({init_y} {vy:+.1f}t))^2 = {R}^2$")
    math_log.append(f"- **현재 중심 좌표:** `({curr_cx:.1f}, {curr_cy:.1f})` / **직선과의 거리 ($d$):** `{d:.2f} m`")
    
    if d < R:
        status_msg = f"⚠️ **동적 충돌 예측 ($t={t}\text{{초}}, d={d:.2f} < R={R}$):** 실시간 평행이동 좌표를 반영해 경로를 재탐색(Re-planning)합니다."
        wp_up, wp_down = get_tangent_waypoints(ax_pos, ay_pos, bx_pos, by_pos, curr_cx, curr_cy, R)
        dist_up = math.hypot(wp_up[0]-ax_pos, wp_up[1]-ay_pos) + math.hypot(bx_pos-wp_up[0], by_pos-wp_up[1])
        dist_down = math.hypot(wp_down[0]-ax_pos, wp_down[1]-ay_pos) + math.hypot(bx_pos-wp_down[0], by_pos-wp_down[1])
        best_wp = wp_up if dist_up <= dist_down else wp_down
        total_dist = min(dist_up, dist_down)
        final_path_x = [ax_pos, best_wp[0], bx_pos]
        final_path_y = [ay_pos, best_wp[1], by_pos]
        ax.plot(best_wp[0], best_wp[1], 'go', markersize=8, label='Re-planned Waypoint')
    else:
        status_msg = f"✅ **안전 주행 중 ($t={t}\text{{초}}, d={d:.2f} \ge R={R}$):** 현재 시점에서 경로 간섭이 없습니다."

# ---------------------------------------------------------
# 4. 공통 시각화 (로봇, 경로, 범례) 및 결과 출력
# ---------------------------------------------------------
# 기존 최단 직선 경로 (점선)
ax.plot([ax_pos, bx_pos], [ay_pos, by_pos], 'k:', alpha=0.5, label='Ideal Direct Path')
# 최종 산출 경로 (파란 실선)
ax.plot(final_path_x, final_path_y, 'b-', linewidth=2.5, label='Optimized Safe Path')

# 출발점 A (로봇 실제 반지름 표시) & 도착점 B
ax.add_patch(patches.Circle((ax_pos, ay_pos), robot_r, color='blue', alpha=0.6, label='Robot (Start A)'))
ax.plot(bx_pos, by_pos, 'b*', markersize=14, label='Target (B)')
ax.legend(loc='lower right', fontsize=8)

col1, col2 = st.columns([1.3, 1])

with col1:
    st.subheader("🗺️ 공장 평면도 시뮬레이션 (Top-View)")
    st.pyplot(fig)

with col2:
    st.subheader("📊 수학적 판별 및 경로 연산 결과")
    if "⚠️" in status_msg or "🚫" in status_msg:
        st.warning(status_msg)
    else:
        st.success(status_msg)
        
    st.metric(
        label="최종 주행 거리 (기존 최단 직선 대비 증가량)",
        value=f"{total_dist:.2f} m",
        delta=f"+{total_dist - direct_dist:.2f} m 우회" if total_dist > direct_dist else "0.00 m (최단 거리)"
    )
    
    st.markdown("### 📐 적용된 공통수학2 수식 로그")
    for log in math_log:
        st.markdown(log)
        
    st.markdown("---")
    st.markdown("""
    **💡 공학적 해석:**  
    - 작업자와 로봇의 물리적 크기를 합산한 **통합 안전 반경($R$)**을 원의 방정식으로 모델링함으로써, 로봇을 점으로 단순화해도 충돌을 100% 방지할 수 있습니다.
    - 장애물이 추가되고 시간 변수($t$)에 따라 평행이동할수록 판별해야 할 부등식과 접선 연산량이 증가하며, 이는 실제 현장에서 고성능 제어 연산이 필수적인 이유를 보여줍니다.
    """)
