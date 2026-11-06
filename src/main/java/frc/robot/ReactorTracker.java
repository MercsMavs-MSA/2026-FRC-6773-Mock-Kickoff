package frc.robot;

import edu.wpi.first.networktables.BooleanArrayEntry;
import edu.wpi.first.networktables.IntegerEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.littletonrobotics.junction.Logger;

// "C:\Program Files\Google\Chrome\Application\chrome.exe" --app="file:///PATH_TO_HTML_HERE"
// --user-data-dir="%TEMP%\frc-tracker"

public class ReactorTracker {
  private static final int[] TIER_SIZES = {20, 16, 12};

  private final BooleanArrayEntry[] entries = new BooleanArrayEntry[3];
  private final boolean[][] state = new boolean[3][];
  private final IntegerEntry lastScoredEntry;

  public ReactorTracker() {
    NetworkTable table = NetworkTableInstance.getDefault().getTable("ReactorTracker");
    for (int i = 0; i < 3; i++) {
      state[i] = new boolean[TIER_SIZES[i]];
      entries[i] = table.getBooleanArrayTopic("Tier" + (i + 1)).getEntry(state[i]);
      entries[i].set(state[i]);
    }
    lastScoredEntry = table.getIntegerTopic("LastScored").getEntry(-1);
    lastScoredEntry.set(-1);
  }

  public void update() {
    for (int i = 0; i < 3; i++) {
      state[i] = entries[i].get(state[i]).clone();
    }
    logState();
  }

  public void markScored(int tier, int index) {
    if (!valid(tier, index)) return;
    state[tier - 1][index] = true;
    entries[tier - 1].set(state[tier - 1]);
    lastScoredEntry.set((tier - 1) * 100 + index);
    logState();
  }

  public void markEmpty(int tier, int index) {
    if (!valid(tier, index)) return;
    state[tier - 1][index] = false;
    entries[tier - 1].set(state[tier - 1]);
    logState();
  }

  public boolean isScored(int tier, int index) {
    if (!valid(tier, index)) return false;
    return state[tier - 1][index];
  }

  public boolean[] getTier(int tier) {
    if (tier < 1 || tier > 3) return new boolean[0];
    return state[tier - 1].clone();
  }

  public void reset() {
    for (int i = 0; i < 3; i++) {
      state[i] = new boolean[TIER_SIZES[i]];
      entries[i].set(state[i]);
    }
    logState();
  }

  private void logState() {
    for (int i = 0; i < 3; i++) {
      Logger.recordOutput("ReactorTracker/Tier" + (i + 1), state[i]);
    }
  }

  private boolean valid(int tier, int index) {
    return tier >= 1 && tier <= 3 && index >= 0 && index < TIER_SIZES[tier - 1];
  }
}
