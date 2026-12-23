; Gripper, after the 1998 AIPS planning competition (Bonet and Geffner 2001,
; section 5.3.3): a robot with two grippers carries balls between two rooms.
(define (domain gripper)
  (:requirements :strips :typing :equality :action-costs)
  (:types room ball gripper)
  (:constants left right - gripper)
  (:predicates (at-robby ?r - room) (at ?b - ball ?r - room)
               (free ?g - gripper) (carry ?b - ball ?g - gripper))
  (:functions (total-cost) - number)
  (:action move
    :parameters (?from - room ?to - room)
    :precondition (at-robby ?from)
    :effect (and (at-robby ?to) (not (at-robby ?from)) (increase (total-cost) 1)))
  (:action pick
    :parameters (?b - ball ?r - room ?g - gripper)
    :precondition (and (at ?b ?r) (at-robby ?r) (free ?g))
    :effect (and (carry ?b ?g) (not (at ?b ?r)) (not (free ?g)) (increase (total-cost) 1)))
  (:action drop
    :parameters (?b - ball ?r - room ?g - gripper)
    :precondition (and (carry ?b ?g) (at-robby ?r))
    :effect (and (at ?b ?r) (free ?g) (not (carry ?b ?g)) (increase (total-cost) 1)))
  ; carry-two: pick, pick, move, drop, drop. Cost 5, the cost of its five steps.
  (:action carry-two
    :parameters (?b1 - ball ?b2 - ball ?from - room ?to - room)
    :precondition (and (not (= ?b1 ?b2)) (at ?b1 ?from) (at ?b2 ?from) (at-robby ?from)
                       (free left) (free right))
    :effect (and (at ?b1 ?to) (at ?b2 ?to) (at-robby ?to)
                 (not (at ?b1 ?from)) (not (at ?b2 ?from)) (not (at-robby ?from))
                 (increase (total-cost) 5))))
