(define (problem aruco_problem)
  (:domain aruco_planning)

  (:objects
    robot1 - robot
    wp0 wp1 wp2 wp3 wp4 - waypoint
    m1 m2 m3 m4 - marker
  )

  (:init
    (at robot1 wp0)

    ;; Marker ↔ waypoint
    (marker-at m1 wp1)
    (marker-at m2 wp2)
    (marker-at m3 wp3)
    (marker-at m4 wp4)

    ;; Initial servo state
    (unservoed m1)
    (unservoed m2)
    (unservoed m3)
    (unservoed m4)

    ;; Ordering chain
    (current m1)
    (next m1 m2)
    (next m2 m3)
    (next m3 m4)
    (last m4)
    
    (scannable wp1)
    (scannable wp2)
    (scannable wp3)
    (scannable wp4)
  )

  (:goal
    (and
      (servoed m1)
      (servoed m2)
      (servoed m3)
      (servoed m4)
    )
  )

)
