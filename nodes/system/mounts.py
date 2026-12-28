"""mounts — 센서가 몸 어디에 달렸나 (한 곳에만 적음, 12-28). base_footprint(몸 중심, 바닥) 기준 m.

  왜: ToF 자리를 tof_node 와 mover 가 따로 적어 둠 → 한쪽만 고치면 서로 다른 자리로 앎. 새로 달거나 다시 재면 여기만 고침.
"""
LASER_X = 0.078               # 라이다 중심 (11-18 실측: 차체 앞 끝에서 4.8 cm 뒤)
TOF_AHEAD_OF_LASER = 0.028    # 라이다 중심 → ToF 앞면 (12-28 Jasper 줄자: 2.75~2.8 cm). mm 단위는 안 중요 (지도 한 칸 5 cm)
TOF_X = LASER_X + TOF_AHEAD_OF_LASER      # 0.106 (전엔 0.13 = 안 재고 추정 → ToF 점이 벽보다 뒤에 찍힘)
TOF_Z = 0.081                 # 바닥 → ToF (11-17 바닥 줄로 계산 8.1 / 7.8)
