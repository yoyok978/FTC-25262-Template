package org.firstinspires.ftc.teamcode.subsystems.vision;

import java.util.ArrayDeque;
import java.util.Collections;

/** Decisions for one fresh camera frame at a time, while parked at the hive. */
final class HiveDetector {
    /** What the camera saw in one fresh, valid frame. */
    enum Reading {
        SAME,  // The upright cluster matches the robot's current side.
        OPPOSITE,  // The upright cluster belongs to the other side.
        NO_TARGET  // The camera reported no upright cluster.
    }

    /** What the robot should do after evaluating recent frames. */
    enum Action {
        WATCH,        // Stay here and collect more evidence.
        READY,        // The shooting position is confirmed. Firing is a separate command.
        SWITCH_SIDE,  // Drive to the other end of the hive.
        HOLD,         // Both ends looked empty. Wait here for a confirmed cluster.
        VISION_FAULT  // Camera data is missing, stale or invalid. Wait for fresh data.
    }

    private final int windowSize;           // Maximum number of recent readings to keep.
    private final int requiredHits;         // SAME readings needed in the window, including the latest.
    private final int requiredMisses;       // Consecutive misses needed to consider switching sides.
    private final boolean continuousSearch; // Keep checking alternate ends even if both look empty.

    // Recent readings at this stop, oldest first.
    private final ArrayDeque<Reading> history = new ArrayDeque<>();
    private int misses;                // Consecutive OPPOSITE or NO_TARGET readings.
    private int oppositeStreak;        // Consecutive OPPOSITE readings that can override HOLD.
    private boolean onLastConfirmedSide;     // This side was the last confirmed shooting position.
    private boolean checkingSecondEnd; // The previous end looked empty, so we're checking the other one.

    /** Validates the detection thresholds and sets the search policy. */
    HiveDetector(int windowSize, int requiredHits, int requiredMisses, boolean continuousSearch) {
        if (windowSize < 1 || requiredHits < 1 || requiredHits > windowSize || requiredMisses < 1) {
            throw new IllegalArgumentException("Invalid hive detection thresholds");
        }
        this.windowSize = windowSize;
        this.requiredHits = requiredHits;
        this.requiredMisses = requiredMisses;
        this.continuousSearch = continuousSearch;
    }

    /** Starts a new stop and records whether this was the last confirmed side. */
    void arrive(boolean previouslyConfirmed) {
        clearFrames();
        onLastConfirmedSide = previouslyConfirmed;
        // Keep checkingSecondEnd across drives so two empty stops can end a search.
    }

    /** Clears recent readings and streaks while preserving search progress. */
    void clearFrames() {
        history.clear();
        misses = 0;
        oppositeStreak = 0;
    }

    /** Records one fresh reading and returns the robot's next action. */
    Action observe(Reading reading) {
        history.addLast(reading);
        if (history.size() > windowSize) history.removeFirst();

        if (reading == Reading.SAME) {
            misses = 0;
            oppositeStreak = 0;
            if (hits() >= requiredHits) {
                checkingSecondEnd = false;
                return Action.READY;
            }
            return Action.WATCH;
        }

        misses++;
        oppositeStreak = reading == Reading.OPPOSITE ? oppositeStreak + 1 : 0;
        if (misses < requiredMisses) return Action.WATCH;

        // A confirmed opposite ID overrides a hold, even if both ends looked empty.
        if (oppositeStreak >= requiredMisses) {
            checkingSecondEnd = false;
            return Action.SWITCH_SIDE;
        }
        if (checkingSecondEnd && !continuousSearch) return Action.HOLD;

        // Losing a confirmed target starts a trip. An empty arrival allows one return.
        checkingSecondEnd = !onLastConfirmedSide;
        return Action.SWITCH_SIDE;
    }

    /** Counts SAME readings in the current window, even if they are separated by misses. */
    int hits() {
        return Collections.frequency(history, Reading.SAME);
    }

    /** Returns the current number of consecutive misses. */
    int misses() {
        return misses;
    }
}
