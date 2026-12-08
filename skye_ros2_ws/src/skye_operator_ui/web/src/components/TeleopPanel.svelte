<script>
  import { createEventDispatcher } from 'svelte';
  import { postCommand } from '../lib/api.js';
  import { commandAllowed } from '../lib/commands.js';
  import SyncCoach from './SyncCoach.svelte';

  export let snapshot = null;

  const dispatch = createEventDispatcher();

  let busyOp = '';

  $: teleopState = snapshot?.teleop?.state;
  $: recording = snapshot?.recording?.active;
  $: leftEnabled = snapshot?.leader_arms?.left_enabled !== false;
  $: rightEnabled = snapshot?.leader_arms?.right_enabled !== false;
  // Pass snapshot into the expression so Svelte re-runs when WS snapshot updates
  // (leftEnabled alone stays true null→READY and would leave buttons stuck disabled).
  $: gateLeft = commandAllowed(
    `leader_left_${leftEnabled ? 'off' : 'on'}`,
    snapshot,
  );
  $: gateRight = commandAllowed(
    `leader_right_${rightEnabled ? 'off' : 'on'}`,
    snapshot,
  );
  $: leaderGateUi = snapshot?.features?.leader_arm_gate !== false;
  $: pendingOp = snapshot?.pending_op;
  $: commandBusy = !!busyOp || !!pendingOp;
  $: viewPoints = snapshot?.view_waypoints?.points ?? [];
  $: viewSide = snapshot?.view_waypoints?.side;
  $: viewStatus = snapshot?.view_waypoints?.status;
  $: viewGotoGate = commandAllowed('view_goto', snapshot);
  $: viewCancelGate = commandAllowed('view_goto_cancel', snapshot);

  const SYNC_BUTTON = { op: 'switch_sync', label: '同步', class: 'btn-primary' };
  const OTHER_BUTTONS = [
    { op: 'switch_teleop', label: '开启遥操', class: 'btn-primary' },
    { op: 'switch_stop', label: '停止遥操', class: 'btn-neutral' },
    { op: 'recorder_start', label: '开始录制', class: 'btn-primary' },
    { op: 'recorder_stop', label: '停止录制', class: 'btn-amber' },
  ];
  const BUTTONS = [SYNC_BUTTON, ...OTHER_BUTTONS];

  // IMPORTANT: read buttonGates[*] directly in the template (not via a helper).
  // Svelte only invalidates `disabled` for dirty deps it sees in the markup;
  // wrapping in check() made updates depend on commandBusy alone, so after
  // SYNCED the buttons stayed stuck in their IDLE allow/deny state.
  $: buttonGates = Object.fromEntries(
    BUTTONS.map((btn) => [btn.op, commandAllowed(btn.op, snapshot)]),
  );

  function pointLabel(pointId) {
    if (pointId?.startsWith('point') && pointId.slice(5)) {
      return `进入 Point${pointId.slice(5)}`;
    }
    return `进入 ${pointId}`;
  }

  async function run(op, extra = {}) {
    if (commandBusy) return;
    const gate = buttonGates[op] ?? commandAllowed(op, snapshot);
    if (!gate.allowed) return;

    busyOp = op;
    try {
      await postCommand(op, extra);
    } catch (err) {
      dispatch('error', err.message);
    } finally {
      busyOp = '';
    }
  }

  async function runViewGoto(pointId) {
    if (commandBusy) return;
    if (!viewGotoGate.allowed) return;
    busyOp = 'view_goto';
    try {
      await postCommand('view_goto', { point: pointId });
    } catch (err) {
      dispatch('error', err.message);
    } finally {
      busyOp = '';
    }
  }

  async function toggleSide(side) {
    if (commandBusy) return;
    const enabled = snapshot?.leader_arms?.[`${side}_enabled`] !== false;
    const op = enabled ? `leader_${side}_off` : `leader_${side}_on`;
    const gate = commandAllowed(op, snapshot);
    if (!gate.allowed) return;
    if (enabled && !confirm('请托住该侧小臂，去使能后会下落。确认关闭？')) return;

    busyOp = op;
    try {
      await postCommand(op);
    } catch (err) {
      const msg = err?.message || String(err);
      // Gate failures are easy to miss in the footer toast — mirror confirm with alert.
      alert(msg);
      dispatch('error', msg);
    } finally {
      busyOp = '';
    }
  }
</script>

<h2 class="panel-title">遥操数采</h2>

<dl class="status-grid">
  <div><dt>遥操状态</dt><dd class="mono">{teleopState ?? '—'}</dd></div>
  <div><dt>录制</dt><dd class="mono">{recording ? '进行中' : '未录制'}</dd></div>
</dl>

<div class="action-grid">
  <button
    type="button"
    class="btn {SYNC_BUTTON.class} action-btn"
    disabled={!buttonGates[SYNC_BUTTON.op]?.allowed || commandBusy}
    title={buttonGates[SYNC_BUTTON.op]?.reason || SYNC_BUTTON.label}
    on:click={() => run(SYNC_BUTTON.op)}
  >
    {SYNC_BUTTON.label}
  </button>
  {#if leaderGateUi}
    <div class="leader-gate-block">
      <div class="leader-gate-row">
        <button
          type="button"
          class="btn btn-neutral action-btn"
          class:btn-amber={!leftEnabled}
          disabled={!gateLeft.allowed || !!snapshot?.leader_arms?.locked || commandBusy}
          title={gateLeft.reason || (leftEnabled ? '关左臂' : '开左臂')}
          on:click={() => toggleSide('left')}
        >
          {leftEnabled ? '关左臂' : '开左臂'}
        </button>
        <button
          type="button"
          class="btn btn-neutral action-btn"
          class:btn-amber={!rightEnabled}
          disabled={!gateRight.allowed || !!snapshot?.leader_arms?.locked || commandBusy}
          title={gateRight.reason || (rightEnabled ? '关右臂' : '开右臂')}
          on:click={() => toggleSide('right')}
        >
          {rightEnabled ? '关右臂' : '开右臂'}
        </button>
      </div>
      <p class="mono leader-gate-status">
        小臂：左{leftEnabled ? '开' : '关'} · 右{rightEnabled ? '开' : '关'}
      </p>
    </div>
  {/if}
  <div class="sync-coach-slot">
    <SyncCoach coach={snapshot?.sync_coach} enterLabel="开遥操" />
  </div>
  {#if viewPoints.length}
    <div class="view-waypoints-block">
      <div class="view-waypoints-row">
        {#each viewPoints as pointId (pointId)}
          <button
            type="button"
            class="btn btn-neutral action-btn"
            class:btn-amber={viewStatus?.point === pointId && viewStatus?.state === 'MOVING'}
            disabled={!viewGotoGate.allowed || commandBusy}
            title={viewGotoGate.reason || pointLabel(pointId)}
            on:click={() => runViewGoto(pointId)}
          >
            {pointLabel(pointId)}
          </button>
        {/each}
        <button
          type="button"
          class="btn btn-neutral action-btn"
          disabled={!viewCancelGate.allowed || commandBusy || viewStatus?.state !== 'MOVING'}
          title={viewCancelGate.reason || '取消视野到位'}
          on:click={() => run('view_goto_cancel')}
        >
          取消到位
        </button>
      </div>
      <p class="mono view-waypoints-status">
        视野臂：{viewSide === 'left' ? '左' : viewSide === 'right' ? '右' : '—'}
        · 状态 {viewStatus?.state ?? 'IDLE'}
        {#if viewStatus?.point}
          · {viewStatus.point}
        {/if}
      </p>
    </div>
  {/if}
  {#each OTHER_BUTTONS as btn (btn.op)}
    <button
      type="button"
      class="btn {btn.class} action-btn"
      disabled={!buttonGates[btn.op]?.allowed || commandBusy}
      title={buttonGates[btn.op]?.reason || btn.label}
      on:click={() => run(btn.op)}
    >
      {btn.label}
    </button>
  {/each}
</div>

<style>
  .leader-gate-block,
  .sync-coach-slot,
  .view-waypoints-block {
    grid-column: 1 / -1;
  }

  .sync-coach-slot :global(.sync-coach) {
    margin-bottom: 0;
  }

  .leader-gate-row,
  .view-waypoints-row {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(7.5rem, 1fr));
    gap: 0.45rem;
  }

  .leader-gate-status,
  .view-waypoints-status {
    margin: 0.35rem 0 0;
    font-size: 0.8rem;
    color: var(--ink-muted);
  }
</style>
