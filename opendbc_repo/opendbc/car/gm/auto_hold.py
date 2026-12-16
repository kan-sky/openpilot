def is_auto_hold(CC, CS):
  # 오토홀드: 운전자 브레이크로 정지해 크루즈가 꺼진 뒤, 브레이크에서 발을 떼도 차가 정지 유지되는 상태
  return (
    CS.autoHold and
    (CS.autoHoldActive or CS.autoHoldActivated or CS.out.autoHoldActivated) and
    not CS.out.cruiseState.enabled and
    not CC.enabled
  )
