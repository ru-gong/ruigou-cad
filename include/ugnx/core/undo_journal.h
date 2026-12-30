#pragma once

#include "ugnx/core/types.h"
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace ugnx {

// Mirrors NX LIBDMAN UNDO_UG_set_mark & JAM Journal Recording from nx-research/09-pipelines/undo-architecture.md
enum class UndoVisibility {
    VisibleToUser = 1, // Appears in Ctrl+Z / Undo dropdown list
    InternalMark = 2,  // Used for preview / dialog Cancel rollback without polluting user Undo list
};

struct UndoMark {
    int markId = 0;
    UndoVisibility visibility = UndoVisibility::VisibleToUser;
    std::string name;         // e.g. "拉伸 (Extrude)", "草图编辑 (Sketch Edit)"
    std::string statePayload; // In-memory document snapshot, possibly referencing pooled imported shapes
    std::uint64_t timestampMs = 0;
};

struct JournalAction {
    std::string commandId;     // e.g. "UG_MODELING_EXTRUDED_FEATURE"
    std::string parametersJson;
    std::uint64_t timestampMs = 0;
};

class UndoJournalManager {
public:
    explicit UndoJournalManager(std::size_t maxMarks = 100);

    // Sets a mark before an edit or preview. Standalone visible marks also update crash recovery.
    int setMark(UndoVisibility vis, const std::string& name, const std::string& currentSerializedState);

    [[nodiscard]] bool canUndo() const noexcept;
    [[nodiscard]] bool canRedo() const noexcept;
    [[nodiscard]] std::string nextUndoName() const;
    [[nodiscard]] std::string nextRedoName() const;
    [[nodiscard]] std::vector<std::string> undoHistoryNames(std::size_t limit = 20) const;

    // Inspect a snapshot before advancing history. Valid until the next stack mutation.
    [[nodiscard]] const std::string* peekUndo() const noexcept;
    [[nodiscard]] const std::string* peekRedo() const noexcept;

    // Restores to the previous user-visible mark, pushing currentSerializedState onto Redo stack
    std::optional<std::string> undo(const std::string& currentSerializedState);
    std::optional<std::string> redo(const std::string& currentSerializedState);

    // Rolls back to a specific markId (e.g. Block UI Cancel rolling back SIMPL preview)
    std::optional<std::string> rollbackToMark(int markId);
    // Retire a preview without rolling back the edit or invalidating redo.
    bool discardMark(std::uint64_t markId);

    void clear();

    // Journal Macro Recording & Replay
    void startRecording();
    void stopRecording();
    [[nodiscard]] bool isRecording() const noexcept { return recording_; }
    void recordAction(const std::string& commandId, const std::string& parametersJson);
    [[nodiscard]] const std::vector<JournalAction>& recordedActions() const noexcept { return journal_; }

    bool saveJournalToFile(const std::string& filePath) const;
    bool loadJournalFromFile(const std::string& filePath);

    // Crash Auto-Recovery file management
    void setAutoRecoveryPath(const std::string& recoveryFilePath);
    bool writeRecoverySnapshot(const std::string& serializedState) const;
    void clearRecoverySnapshot() const;
    [[nodiscard]] static bool hasPendingRecovery(const std::string& recoveryFilePath);

private:
    std::size_t maxMarks_ = 100;
    int nextMarkId_ = 1;
    std::vector<UndoMark> undoStack_;
    std::vector<UndoMark> redoStack_;

    bool recording_ = false;
    std::vector<JournalAction> journal_;
    std::string recoveryPath_;
};

} // namespace ugnx
