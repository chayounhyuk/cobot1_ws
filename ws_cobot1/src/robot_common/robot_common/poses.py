"""모든 step이 함께 쓰는 홈 자세. 2026-12-16 step3 pick/config.py에서 같은 값으로 옮겼다(step3에는 원본이 남아 있다).

HOME은 관절 6개의 목표 각도 J1~J6(도)다.
P_HOME은 HOME 관절각에서의 GripperDA_v1 TCP 자세, Base 기준 [X, Y, Z(mm), A, B, C(도, ZYZ)]다.
"""
HOME = [0, 0, 90, 0, 90, 0]
P_HOME = [366.11, 5.08, 216.45, 89.96, -179.91, 90.04]
