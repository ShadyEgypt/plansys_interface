(define (domain aruco_planning)

  (:requirements
    :strips
    :typing
    :equality
    :fluents
    :durative-actions
  )

  (:types
    robot
    waypoint
    marker
  )

  (:predicates
    ;; ROBOT STATE
    (at ?r - robot ?w - waypoint)

    ;; ENVIRONMENT KNOWLEDGE
    (marker-at ?m - marker ?w - waypoint)

    ;; SERVO STATE
    (servoed ?m - marker)
    (unservoed ?m - marker)

    ;; ORDERING STATE MACHINE
    (current ?m - marker)
    (next ?m1 - marker ?m2 - marker)
    (last ?m - marker)

    ;; SCANNING / ARRANGING PHASE
    (scannable ?w - waypoint)
    (scanned ?w - waypoint)
    (arranged)
  )

  ;; ======================
  ;; NAVIGATION
  ;; ======================
  (:durative-action navigate
    :parameters (?r - robot ?from - waypoint ?to - waypoint)
    :duration (= ?duration 5)
    :condition (and
      (at start (at ?r ?from))
    )
    :effect (and
      (at start (not (at ?r ?from)))
      (at end (at ?r ?to))
    )
  )

  ;; ======================
  ;; SCAN WAYPOINT
  ;; ======================
  (:durative-action scan_waypoint
    :parameters (?r - robot ?w - waypoint)
    :duration (= ?duration 3)
    :condition (and
      (at start (at ?r ?w))
      (at start (scannable ?w))
    )
    :effect (and
      (at end (scanned ?w))
    )
  )

  ;; ======================
  ;; ARRANGE WAYPOINTS
  ;; ======================
  (:durative-action arrange_waypoints
    :parameters (?wp1 - waypoint ?wp2 - waypoint ?wp3 - waypoint ?wp4 - waypoint)
    :duration (= ?duration 2)
    :condition (and
      (at start (scanned ?wp1))
      (at start (scanned ?wp2))
      (at start (scanned ?wp3))
      (at start (scanned ?wp4))

      (at start (not (= ?wp1 ?wp2)))
      (at start (not (= ?wp1 ?wp3)))
      (at start (not (= ?wp1 ?wp4)))
      (at start (not (= ?wp2 ?wp3)))
      (at start (not (= ?wp2 ?wp4)))
      (at start (not (= ?wp3 ?wp4)))
    )
    :effect (and
      (at end (arranged))
    )
  )

  ;; ======================
  ;; SERVO ACTION (ORDERED)
  ;; ======================
  (:durative-action do_servo
    :parameters (?r - robot ?w - waypoint ?m - marker ?m_next - marker)
    :duration (= ?duration 4)
    :condition (and
      (at start (at ?r ?w))
      (at start (marker-at ?m ?w))
      (at start (current ?m))
      (at start (next ?m ?m_next))
      (at start (unservoed ?m))
      (over all (arranged))
    )
    :effect (and
      (at end (servoed ?m))
      (at end (not (unservoed ?m)))
      (at end (not (current ?m)))
      (at end (current ?m_next))
    )
  )

  ;; ======================
  ;; SERVO LAST
  ;; ======================
  (:durative-action do_servo_last
    :parameters (?r - robot ?w - waypoint ?m - marker)
    :duration (= ?duration 4)
    :condition (and
      (at start (at ?r ?w))
      (at start (marker-at ?m ?w))
      (at start (current ?m))
      (at start (last ?m))
      (at start (unservoed ?m))
      (over all (arranged))
    )
    :effect (and
      (at end (servoed ?m))
      (at end (not (unservoed ?m)))
      (at end (not (current ?m)))
    )
  )

)
