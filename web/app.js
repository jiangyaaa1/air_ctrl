const page = document.getElementById('page');
const route = ['/settings', '/telemetry', '/debug', '/constraints', '/logic'].includes(location.pathname) ? location.pathname : '/';
const titles = {'/':'总览','/settings':'飞行参数','/telemetry':'接收数据','/debug':'调试与构建','/constraints':'代码限制','/logic':'业务逻辑'};
document.getElementById('breadcrumb').textContent = titles[route];
document.querySelector(`[data-route="${route}"]`)?.classList.add('active');

let token = '';
let serverCapabilities = null;
let latest = null;
let dirty = false;
let renderedConfigKey = null;
let toastTimer;
const histories = [];
const groups = [
  {name:'航点 1', hint:'X/Y 相对解锁时的起飞点，沿 PX4 本地水平轴；高度使用姿态补偿后的离地高度，向上为正。', fields:[
    ['target_x_m','航点 1 X','m','-30 ～ 30'],['target_y_m','航点 1 Y','m','-30 ～ 30'],['target_up_m','航点 1 高度','m','0 ～ 20']]},
  {name:'运动与任务', hint:'速度是设定点上限；实际速度还受航段长度、加速度、PX4 和机体限制。', fields:[
    ['horizontal_speed_m_s','水平运行速度','m/s','0.1 ～ 20'],['climb_rate_m_s','航点巡航升降速度','m/s','0.1 ～ 20；起飞及普通航点使用'],
    ['hover_ms','抵达后悬停','ms','0 ～ 600000'],['arrival_xy_m','水平抵达误差','m','0.05 ～ 2'],['arrival_z_m','高度抵达误差','m','0.05 ～ 2']]},
  {name:'平滑起飞', hint:'起飞使用独立加速度平滑加减速，并结合实测高度与竖直速度减速；不设置参考高度最大超前限制。起飞速度上限仍使用航点巡航升降速度。', fields:[
    ['takeoff_accel_m_s2','起飞加速度','m/s²','0.1 ～ 5；默认 0.5']]},
  {name:'加速度设置', hint:'水平轨迹按飞机实际位置和速度规划；水平加减速度取两个水平加速度参数的较小值。这里的上升加速度用于普通航点；目标接近还受独立高度防护加速度限制；平滑起飞使用独立参数。普通下降仍按 1.5 m/s²。', fields:[
    ['horizontal_accel_m_s2','水平加速度','m/s²','0.1 ～ 200'],['horizontal_tracking_accel_m_s2','可实现水平加减速度','m/s²','0.1 ～ 200'],
    ['horizontal_lead_m','水平设定点最大超前','m','0.1 ～ 2'],['climb_accel_m_s2','上升加速度','m/s²','0.1 ～ 100']]},
  {name:'相机目标与撞击速度', hint:'完成预设航点后，使用拍摄时刻的位置与姿态将相机相对坐标转换为目标。丢目标后不设超时，继续飞向最后目标；有效新坐标才更新。水平运行速度同样用于相机接近；撞击速度大于运行速度时允许加速到撞击速度。目标点速度为 0 时减速到点；大于 0 时按设定速度通过目标点，越过目标平面后制动；制动结束后收到新的有效图像，先在当前位置重新定高，再次接近，没有新目标则以最后目标坐标保持，越过后会向该点回调。横向纠偏根据目标位置和实测侧滑速度计算，转向根据有效图像水平误差独立控制。最终仍受水平速度、目标接近升降速度、加速度、可用距离与 PX4 限制；不保证实机一定达到。', fields:[
    ['vision_pursuit_speed_m_s','目标点撞击速度','m/s','0 ～ 20；0 = 到点停止'],
    ['vision_climb_rate_m_s','目标接近升降速度','m/s','0.1 ～ 20；实际与接近高度防护速度取较小值']]},
  {name:'末航点定高完成条件', hint:'末航点保持水平位置调高，实际高度误差不超过设定值，且实测竖直速度绝对值小于设定值，连续满足设定的稳定时间后继续接近目标。修改条件会重新计时；高度通过多帧一致确认后采用；接近期继续限速，末端冻结最后确认高度。', fields:[
    ['vision_height_align_speed_m_s','末航点调高速度上限','m/s','0.05 ～ 2.00；默认 0.30；仅原地竖直调高使用'],
    ['vision_height_align_accel_m_s2','末航点调高加速度上限','m/s²','0.10 ～ 5.00；默认 0.50；用于竖直加速与减速'],
    ['vision_height_tolerance_m','定高允许高度误差','m','0.01 ～ 0.50；默认 0.05 m = 5 cm'],
    ['vision_height_stable_speed_m_s','定高稳定竖直速度阈值','m/s','0.01 ～ 1.00；默认 0.10；取实测速度绝对值'],
    ['vision_height_stable_ms','定高连续稳定时间','ms','0 ～ 10000；默认 300；0 = 条件满足后立即继续']]},
  {name:'相机外参（仅原始 CV 坐标生效）', hint:'FRD 已由相机补偿，以下外参不会重复叠加。CV 使用 FLU：前、左、上；安装角按右手 Rz·Ry·Rx。', fields:[
    ['cam_tx_m', '相机前向偏移', 'm', '-2 ～ 2；初值 0'],
    ['cam_ty_m', '相机左向偏移', 'm', '-2 ～ 2；初值 0'],
    ['cam_tz_m', '相机上向偏移', 'm', '-2 ～ 2；初值 0.05'],
    ['cam_roll_deg', '相机安装横滚角', '°', '-180 ～ 180；初值 0'],
    ['cam_pitch_deg', '相机安装俯仰角', '°', '-180 ～ 180；初值 0'],
    ['cam_yaw_deg', '相机安装偏航角', '°', '-180 ～ 180；初值 0']]},
  {name:'测距安装与视觉时间', hint:'测距前/右偏移用于高度反馈。下向偏移仅修正视觉目标高度，按曝光姿态投影；水平时填 −0.10 会将视觉目标高度降低 0.10 m，不改变地面测距、起飞高度或解锁检查。时间模式 0 使用已同步的相机曝光时间，不再减延迟；模式 1 按接收时间减总延迟估算。', fields:[
    ['rf_tx_m', '测距前向偏移', 'm', '-2 ～ 2；初值 0'],
    ['rf_ty_m', '测距右向偏移', 'm', '-2 ～ 2；初值 0'],
    ['rf_tz_m', '测距下向偏移（仅视觉目标）', 'm', '-2 ～ 2；初值 0；负值降低视觉目标高度'],
    ['vis_time_mode', '视觉时间模式（0＝相机曝光，1＝接收减延迟）', '', '0 ～ 1；初值 0'],
    ['vis_latency_ms', '接收模式总延迟', 'ms', '0 ～ 300；初值 45']]},
  {name:'接近高度滤波与末端防护', hint:'基准标定开关默认关闭：拆桨验证基准后再设为 1。以下筛选和末端锁定只影响高度；高度不合格时保留最后可信高度，有效的前向、左右目标和图像转向仍独立更新。定高完成后才开始水平接近；丢目标继续执行最后坐标。接触点偏移使用 FLU，按完整姿态旋转补偿。', fields:[
    ['hit_tx_m', '接触点前向偏移', 'm', '-2 ～ 2；初值 0'],
    ['hit_ty_m', '接触点左向偏移', 'm', '-2 ～ 2；初值 0'],
    ['hit_tz_m', '接触点上向偏移', 'm', '-2 ～ 2；初值 0'],
    ['vision_height_approach_speed_m_s', '接近高度防护速度上限', 'm/s', '0.05 ～ 2；初值 0.3'],
    ['vision_height_approach_accel_m_s2', '接近高度防护加速度上限', 'm/s²', '0.1 ～ 5；初值 0.5'],
    ['vision_height_gate_calibrated', '高度基准已标定（0＝否，1＝启用门控）', '', '0 ～ 1；初值 0'],
    ['vision_height_gate_half_m', '接近高度门控半宽', 'm', '0.01 ～ 1；初值 0.3'],
    ['vision_height_consist_frames', '高度一致确认帧数', '帧', '3 ～ 9；初值 3'],
    ['vision_height_consist_span_m', '一致窗口最大极差', 'm', '0.01 ～ 0.5；初值 0.1'],
    ['vision_height_pitch_rate_rad_s', '曝光时俯仰角速度上限', 'rad/s', '0.1 ～ 5；初值 0.8'],
    ['vision_height_min_dist_m', '视觉高度最小水平距离', 'm', '0.1 ～ 10；初值 0.6'],
    ['vision_height_max_dist_m', '视觉高度最大水平距离', 'm', '1 ～ 100；初值 30'],
    ['vision_height_blind_lock_m', '末端高度锁定距离', 'm', '0.1 ～ 10；初值 0.7'],
    ['vision_height_loss_lock_ms', '后半程丢帧锁定时间', 'ms', '50 ～ 1000；初值 200'],
    ['vision_height_window_gap_ms', '一致窗口断流清空时间', 'ms', '50 ～ 2000；初值 300']]},
  {name:'姿态保护', hint:'倾角上限是机体相对竖直方向的总倾角，横滚与俯仰会合成计算；超过上限请求降落。默认 34.77°，对应原代码常量；姿态数据超过 500 ms 未更新仍会触发保护。', fields:[
    ['safety_tilt_limit_deg','倾角保护上限','°','5 ～ 90；总倾角']]},
  {name:'解锁与 Offboard', hint:'先确认 Offboard，再由板子请求正常解锁；PX4 的预检拒绝仍然有效。', fields:[
    ['arm_wait_ms','首次解锁等待','ms','500 ～ 30000'],['arm_retry_ms','解锁重试间隔','ms','500 ～ 10000'],
    ['offboard_prestream_ms','Offboard 预发送','ms','1000 ～ 10000'],['mode_retry_ms','模式重试间隔','ms','500 ～ 10000'],
    ['land_retry_ms','降落重试间隔','ms','500 ～ 10000']]},
  {name:'链路与定位', hint:'心跳超时设为 0 表示无限等待：首次仍需收到飞控心跳，之后不会仅因心跳超时终止任务；位置等必要数据正常时继续发送 Offboard 目标。大于 0 时，超过设定时间未收到心跳会终止任务。', fields:[
    ['position_timeout_ms','位置数据超时','ms','200 ～ 5000'],['heartbeat_timeout_ms','心跳超时（0＝无限等待）','ms','0 或 500 ～ 10000；1500 = 1.5 秒'],
    ['setpoint_period_ms','普通设定点周期','ms','40 ～ 200；视觉接近由 6m 起逐步加快，2m 内 20ms']]},
];

function esc(v){return String(v ?? '').replace(/[&<>"']/g, ch=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[ch]));}
function fixed(v,n=2){return typeof v==='number'&&Number.isFinite(v)?v.toFixed(n):'—';}
function count(v){return typeof v==='number'?v.toLocaleString('zh-CN'):'—';}
function showToast(message){const e=document.getElementById('toast');e.textContent=message;e.classList.add('visible');clearTimeout(toastTimer);toastTimer=setTimeout(()=>e.classList.remove('visible'),4500);}
function heading(kicker,title,description,actions=''){return `<div class="heading"><div><div class="eyebrow">${kicker}</div><h1>${title}</h1><p>${description}</p></div>${actions?`<div class="heading-actions">${actions}</div>`:''}</div>`;}
function cardMetric(label,id,unit,foot){return `<article class="card"><div class="metric-label">${label}</div><div class="metric-value"><span id="${id}">—</span>${unit?`<span class="unit">${unit}</span>`:''}</div><div class="metric-foot">${foot}</div></article>`;}
function statusHTML(){return `<div id="status-row" class="status-row warn"><span class="icon">◌</span><span id="status-message">正在检查 STM32 调试连接…</span></div>`;}
function overview(){return `${heading('MISSION OVERVIEW','飞行总览','以起飞点为相对原点，实时查看板子接收的位置和目标。','<a class="button" href="/settings">修改目标参数 →</a>')}${statusHTML()}
<div class="grid cols-4">${cardMetric('飞控状态','armed','', '由 PX4 心跳确认')}${cardMetric('当前高度','altitude','m','等待高度基准')}${cardMetric('目标离地高度','target-up','m','与飞机高度使用同一地面基准')}${cardMetric('解锁请求','arm-count','次','由 STM32 发出')}</div>
<section id="resume-panel" class="resume-panel" hidden><div><strong>已降落上锁，等待继续指令</strong><small id="resume-note">确认现场允许再次起飞后，点击按钮由 STM32 按正常预检解锁并飞往下一航点。</small></div><button id="resume-btn" class="button primary" type="button">继续任务并解锁</button></section>
<div class="grid cols-2" style="margin-top:17px"><section class="card"><div class="section-head" style="margin:0 0 12px"><h2>起飞点平面图</h2><span class="live-tag">LIVE / XY</span></div><div class="diagram"><canvas id="xy-canvas" aria-label="当前与目标水平位置"></canvas></div><div class="legend"><span><i class="position"></i>当前位置</span><span><i class="target"></i>目标位置</span><span>中心为起飞点 (0,0)</span></div></section>
<section class="card"><h2>任务与链路</h2><div class="key-list"><div class="key-row"><span>飞行模式</span><strong id="flight-mode">—</strong></div><div class="key-row"><span>当前航点</span><strong id="waypoint-progress">—</strong></div><div class="key-row"><span>水平定位估计</span><strong id="estimate-status">—</strong></div><div class="key-row"><span>相对位置 (X, Y, Z)</span><code id="relative-xyz">—</code></div><div class="key-row"><span>目标位置 (X, Y, Z)</span><code id="target-xyz">—</code></div><div class="key-row"><span>设定点 (X, Y, Z)</span><code id="setpoint-xyz">—</code></div><div class="key-row"><span>心跳 / 位置数据时龄</span><code id="ages">—</code></div><div class="key-row"><span>最近飞控消息</span><strong id="last-status">—</strong></div></div></section></div>`;}
const actionOptions=[['next','停稳后继续下一航点（末点自动降落）'],['fly_through','不减速通过此点 · 直通下一点'],['fly_through_impact_skip','旧配置：直通下一点（撞击触发已停用）'],['fly_through_impact_hold','旧配置：直通下一点（撞击悬停已停用）'],['land_stop','降落上锁 · 结束任务'],['land_rearm','降落上锁 · 自动再解锁前往下一点'],['land_wait','降落上锁 · 等待网页指令再解锁'],['hold','持续悬停 · 保持此航点']];
function actionSelect(name,value='next'){return `<select name="${name}" aria-label="到达后动作">${actionOptions.map(([key,label])=>`<option value="${key}"${key===value?' selected':''}>${label}</option>`).join('')}</select>`;}
const visionGuardBounds={"cam_tx_m": [-2, 2], "cam_ty_m": [-2, 2], "cam_tz_m": [-2, 2], "cam_roll_deg": [-180, 180], "cam_pitch_deg": [-180, 180], "cam_yaw_deg": [-180, 180], "rf_tx_m": [-2, 2], "rf_ty_m": [-2, 2], "rf_tz_m": [-2, 2], "vis_time_mode": [0, 1], "vis_latency_ms": [0, 300], "hit_tx_m": [-2, 2], "hit_ty_m": [-2, 2], "hit_tz_m": [-2, 2], "vision_height_approach_speed_m_s": [0.05, 2], "vision_height_approach_accel_m_s2": [0.1, 5], "vision_height_gate_calibrated": [0, 1], "vision_height_gate_half_m": [0.01, 1], "vision_height_consist_frames": [3, 9], "vision_height_consist_span_m": [0.01, 0.5], "vision_height_pitch_rate_rad_s": [0.1, 5], "vision_height_min_dist_m": [0.1, 10], "vision_height_max_dist_m": [1, 100], "vision_height_blind_lock_m": [0.1, 10], "vision_height_loss_lock_ms": [50, 1000], "vision_height_window_gap_ms": [50, 2000]};
const visionIntegerFields = new Set(['vis_time_mode','vision_height_gate_calibrated','vision_height_consist_frames','vision_height_loss_lock_ms','vision_height_window_gap_ms']);
function numericBounds(name){
  if(visionGuardBounds[name])return ` min="${visionGuardBounds[name][0]}" max="${visionGuardBounds[name][1]}"`;
  if(name==='vision_height_stable_ms')return ' min="0" max="10000"';
  const heightBounds={vision_height_tolerance_m:[0.01,0.5],vision_height_stable_speed_m_s:[0.01,1],vision_height_align_speed_m_s:[0.05,2],vision_height_align_accel_m_s2:[0.1,5]};
  if(heightBounds[name])return ` min="${heightBounds[name][0]}" max="${heightBounds[name][1]}"`;
  const takeoffBounds={takeoff_accel_m_s2:[0.1,5]};
  if(takeoffBounds[name])return ` min="${takeoffBounds[name][0]}" max="${takeoffBounds[name][1]}"`;
  if(name==='safety_tilt_limit_deg')return ' min="5" max="90"';
  if(name==='vision_follow_distance_m')return ' min="0" max="10"';
  if(name==='heartbeat_timeout_ms')return ' min="0" max="10000"';
  if(name==='vision_pursuit_speed_m_s')return ' min="0" max="20"';
  if(name==='impact_threshold_m_s2')return ' min="15" max="80"';
  if(name==='impact_max_retreat_m')return ' min="0" max="2"';
  const accelLimits={horizontal_accel_m_s2:200,horizontal_tracking_accel_m_s2:200,climb_accel_m_s2:100};
  const max=accelLimits[name]!==undefined?accelLimits[name]:(name.endsWith('_accel_m_s2')?30:['horizontal_speed_m_s','departure_speed_m_s','climb_rate_m_s','vision_climb_rate_m_s'].includes(name)?20:name==='horizontal_lead_m'?2:null);
  return max===null?'':` min="0.1" max="${max}"`;
}
function waypointRow(point={x_m:0,y_m:0,up_m:0.3},action='next',index=2){return `<div class="waypoint-row"><div class="waypoint-row-head"><span class="waypoint-badge">${index}</span><strong>航点 ${index}</strong><button type="button" class="remove-waypoint" aria-label="删除航点 ${index}">删除</button></div><div class="waypoint-fields"><label>X <input class="wp-x" type="number" step="0.01" min="-30" max="30" required value="${esc(point.x_m)}"></label><label>Y <input class="wp-y" type="number" step="0.01" min="-30" max="30" required value="${esc(point.y_m)}"></label><label>高度 <input class="wp-up" type="number" step="0.01" min="0" max="20" required value="${esc(point.up_m)}"></label><label class="waypoint-action">到达后 ${actionSelect('wp-action',action)}</label></div></div>`;}
function settings(){const sections=groups.map(g=>`<section class="parameter-group"><h2>${g.name}</h2><p>${g.hint}</p><div class="form-grid">${g.fields.map(([name,label,unit,range])=>`<label class="field"><span class="field-label"><span>${label}</span><em>${unit}</em></span><input name="${name}" type="number" step="${((unit==='ms'&&name!=='vis_latency_ms')||visionIntegerFields.has(name))?'1':'0.01'}"${numericBounds(name)} required><small>${range}</small></label>`).join('')}</div></section>`).join('');return `${heading('FLIGHT PARAMETERS','飞行参数','设置航点顺序与到达动作。降落上锁动作会等待 PX4 确认落地。')}${statusHTML()}<form id="config-form"><section class="mission-panel"><div><span class="eyebrow">MISSION START</span><h2>任务启动</h2><p>关闭自动解锁后，STM32 会等待手动解锁；自动恢复航点仍按该航点动作执行。</p></div><label class="switch-line"><span>首次上电自动解锁</span><input name="auto_arm" type="checkbox"><i></i></label></section><section class="mission-panel"><div><span class="eyebrow">TAKEOFF CONFIRMATION</span><h2>离地确认保护</h2><p>开启时，测距、高度、飞控离地状态和速度需连续一致，且达到目标高度附近（较高目标至少离地 0.8 米），才允许水平运动；20 秒未确认则请求降落。飞行中切换会在下次解锁时生效。</p></div><label class="switch-line"><span>启用离地确认保护</span><input name="takeoff_confirmation_enabled" type="checkbox"><i></i></label></section><section class="mission-panel"><div><span class="eyebrow">LATERAL DEPARTURE</span><h2>横向偏离保护</h2><p>开启时，起飞后前 6 秒若离起飞点超过 0.08 m 且继续向外移动超过 0.20 m/s，就请求降落。该开关不影响离地确认。</p></div><label class="switch-line"><span>启用横向偏离保护</span><input name="takeoff_protection_enabled" type="checkbox"><i></i></label></section>${sections}<section class="parameter-group"><div class="waypoint-section-head"><div><span class="eyebrow">WAYPOINT ACTIONS</span><h2>航点到达动作</h2><p>“停稳后继续”按悬停时间等待；“直通”在急转弯或反向时仍会减速。旧撞击动作现在按普通直通处理。</p></div><button id="add-waypoint" type="button" class="button">＋ 添加航点</button></div><div class="waypoint-row first-waypoint"><div class="waypoint-row-head"><span class="waypoint-badge">1</span><strong>航点 1</strong><small>坐标在上方“航点 1”区域设置</small></div><label class="first-action">到达后 ${actionSelect('first_action','land_stop')}</label></div><div id="waypoint-list" class="waypoint-list"></div><p class="small-note mission-note">最多 8 个航点。“持续悬停”在到点等待结束后保持当前航点，直到网页更改任务或人工接管；直通动作只适用于有下一航点的点；IMU 撞击跳点和撞击悬停已停用。</p></section><div class="savebar"><div><strong id="save-state">等待加载参数</strong><small>飞行中修改航点表会保持当前序号；进入降落后不能取消该次降落。</small></div><button class="button primary" type="submit" id="save-btn">保存并应用</button></div></form>`;}
function table(rows){return `<div class="table-wrap"><table class="data-table"><thead><tr><th>数据</th><th>当前值</th><th>说明</th></tr></thead><tbody>${rows.map(([label,id,note])=>`<tr><td>${label}</td><td id="${id}">—</td><td>${note}</td></tr>`).join('')}</tbody></table></div>`;}
function telemetry(){return `${heading('MAVLINK RECEIVE','接收数据','从 STM32 内存读取解析后的 PX4 心跳、位置、应答与状态消息。')}${statusHTML()}<p><a class="button" href="/logs">打开 SD 卡日志下载</a></p>${flashPanel()}${recordingPanel()}<div class="grid cols-4">${cardMetric('接收字节','rx-bytes','B','UART8 / 飞控')}${cardMetric('有效帧','rx-frames','帧','MAVLink CRC 验证后')}${cardMetric('位置帧','rx-positions','帧','LOCAL_POSITION_NED')}${cardMetric('状态消息','rx-statuses','条','STATUSTEXT')}</div>
<div class="grid cols-2" style="margin-top:17px"><section class="card"><h2>位置与坐标</h2>${table([['本地 NED X','ned-x','飞控原点，向北'],['本地 NED Y','ned-y','飞控原点，向东'],['本地 NED Z','ned-z','飞控原点，向下'],['起飞原点 X / Y / Z','home-xyz','解锁时冻结'],['相对 X / Y / 上','rel-xyz','网页目标使用的坐标'],['设定点 X / Y / 上','set-xyz','限速后的输出']])}</section>
<section class="card"><h2>心跳与应答</h2>${table([['飞控系统 ID','sysid','从 PX4 心跳识别'],['解锁状态','arm-state','HEARTBEAT base_mode'],['Offboard 状态','offboard-state','HEARTBEAT custom_mode'],['当前航点','waypoint-state','从 1 开始计数'],['Offboard 请求次数','mode-count','由 STM32 发出'],['Offboard ACK 结果','mode-ack','0 接受；1 暂时拒绝'],['解锁 ACK 结果','ack-result','0 接受；1 暂时拒绝；其他见 PX4 消息'],['解锁 ACK 时龄','ack-age','距上次 COMMAND_ACK'],['估计器标志','estimator-flags','ESTIMATOR_STATUS.flags'],['位置与速度有效性','estimator-valid','水平/垂直位置与速度状态'],['估计器消息时龄','estimator-age','超过 1.5 秒视为过期'],['高度保护状态','safety-state','锁定后不自动恢复任务'],['测距升高量','safety-height','相对地面基准，已按倾角修正'],['测距与本地高度差','safety-error','持续超过 0.35 m 触发保护'],['保护触发时间','safety-time','STM32 上电后的时间'],['最后收到的消息 ID','last-msgid','MAVLink msgid'],['UART 错误码','uart-error','HAL_UART ErrorCode']])}</section></div>
<section class="card" style="margin-top:17px"><h2>最近飞控状态文字</h2><div id="status-text" class="codebox">等待 STATUSTEXT…</div><div class="small-note" style="margin-top:10px">本页只观察 STM32 收到的数据；总览页的继续按钮只在计划降落上锁后请求 STM32 恢复任务，解锁仍由固件按 PX4 正常预检执行。</div></section>`;}
function debug(){return `${heading('DEBUG & BUILD','调试与构建','检查网页写入状态，并在源代码参数修改后构建固件。')}${statusHTML()}
<div class="grid cols-2"><section class="card"><h2>当前状态</h2><div class="key-list"><div class="key-row"><span>OpenOCD / J-Link</span><strong id="debug-link">—</strong></div><div class="key-row"><span>MCU 运行</span><strong id="debug-running">—</strong></div><div class="key-row"><span>网页参数</span><strong id="debug-saved">已从 config.json 加载</strong></div><div class="key-row"><span>板上已应用</span><strong id="debug-applied">—</strong></div><div class="key-row"><span>固件运行时间</span><code id="debug-uptime">—</code></div><div class="key-row"><span>接收心跳 / 位置</span><code id="debug-rx">—</code></div></div><div class="divider"></div><div class="small-note">网页只在固件构建标识与当前 ELF 一致时写入内存；继续任务按钮仅在计划降落上锁后可用。重编译后需通过 VS Code 调试入口烧录新固件。</div></section>
<section class="card"><h2>工作流程</h2><div class="steps"><div class="step"><div><b>启动本地网页</b>在项目目录运行 <code>python3 web/server.py</code>，打开终端显示的网页地址。</div></div><div class="step"><div><b>构建并烧录</b>点击下方“构建 Debug”，然后在 VS Code 选择 STM32 Cortex-Debug 配置并按 F5。</div></div><div class="step"><div><b>让 MCU 继续运行</b>若调试器停在 <code>main()</code>，再按一次 F5。保持 OpenOCD 调试会话，网页才可热更新。</div></div><div class="step"><div><b>修改目标与查看接收数据</b>在“飞行参数”保存；“接收数据”显示板子解析的 MAVLink 数据。</div></div></div><div class="divider"></div><button id="build-btn" class="button primary">构建 Debug</button><span class="small-note" style="margin-left:10px">仅编译；不自动烧录或解锁</span></section></div>
<section class="card" style="margin-top:17px"><h2>构建输出</h2><div id="build-output" class="codebox">尚未运行构建。</div></section>`;}

page.classList.toggle('analysis-page',isAnalysisRoute());page.innerHTML = ({'/':overview,'/settings':settings,'/telemetry':telemetry,'/debug':debug,'/constraints':()=>analysisPage('constraints'),'/logic':()=>analysisPage('logic')})[route]();

function set(id,value){const node=document.getElementById(id);if(node)node.textContent=value;}
function updateBanner(state){const row=document.getElementById('status-row');const message=document.getElementById('status-message');const dot=document.getElementById('link-dot');let tone='error';let text=state.reason||'OpenOCD 尚未连接';if(state.connected&&state.running&&state.applied){tone='good';text='调试连接正常 · STM32 正在运行 · 参数已应用';}else if(state.link_connected||state.connected){tone='warn';}if(state.safety?.fault){tone='error';text=`任务保护已锁定：${state.safety.message}；已停止位置指令，请求正常降落`;}row.className=`status-row ${tone==='good'?'':tone}`;message.textContent=text;dot.className=`status-dot ${tone==='good'?'good':tone==='warn'?'warn':''}`;set('link-text',state.running?'STM32 在线':(state.link_connected||state.connected)?'调试链路已连接 / 等待遥测':'离线 / 等待调试');}
function estimatorState(t){
  if(!t || t.estimator_age_ms===null || t.estimator_age_ms>1500)return '未收到 / 已过期';
  if(t.estimator_flags&128)return '无效：恒位置模式';
  if(t.estimator_flags&2048)return '加速度计状态异常';
  if(!(t.estimator_flags&24))return '水平位置无效';
  if((t.estimator_flags&6)!==6 || !(t.estimator_flags&32))return '垂直位置或速度状态无效';
  return '本地位置与速度有效';
}
function uartErrorState(v){
  if(typeof v!=='number')return '—';
  if(v===0)return '0 / 无错误';
  const parts=[];
  if(v&0x80000000)parts.push('发送失败');
  if(v&0x40000000)parts.push('接收错误');
  if(v&0x3fffffff)parts.push(`HAL 0x${(v&0x3fffffff).toString(16).toUpperCase()}`);
  return parts.join(' / ');
}
function updateOverview(s){
  const t=s.telemetry,c=s.config;
  const points=[{x_m:c.target_x_m,y_m:c.target_y_m,up_m:c.target_up_m},...c.extra_waypoints];
  const index=Math.min(t?.waypoint_index??0,points.length-1), target=points[index];
  set('armed',t?(t.armed?'已解锁':'未解锁'):'—');
  set('altitude',fixed(s.safety?.version>=2 ? (s.safety.height_ready?s.safety.height_agl:null):t?.relative_up));
  const altitudeCard=document.getElementById('altitude')?.closest('.card');
  if(altitudeCard){altitudeCard.querySelector('.metric-label').textContent=s.safety?.version>=2?'当前离地高度':'当前相对高度';altitudeCard.querySelector('.metric-foot').textContent=s.safety?.version>=2?(s.safety.height_ready?'下视测距＋采样时刻姿态补偿':'等待有效测距与姿态历史'):'相对起飞点，向上为正';}
  set('target-up',fixed(s.safety?.version>=2?s.safety.target_height_agl:target.up_m));
  set('arm-count',count(t?.arm_request_count));
  set('flight-mode',t?(t.terminal?'任务已停止':t.mission_phase===3?'已上锁，等待继续指令':t.mission_phase===2?'正在再次解锁':t.landing?'降落与上锁中':t.impact_hold_active?(t.impact_braking?'撞击后制动中':'撞击后持续悬停'):t.offboard?'Offboard':'非 Offboard'):'—');
  if(s.safety?.fault)set('flight-mode',`保护已锁定：${s.safety.message}`);
  else if(t&&s.safety?.waiting&&(!t.armed||(s.safety.waiting===10||s.safety.waiting===11)))set('flight-mode',s.safety.message);
  const resumePanel=document.getElementById('resume-panel');
  resumePanel.hidden=!(t?.mission_phase===3 && !t.terminal);
  const canResume=s.applied && s.running && !t?.armed &&
    t?.waypoint_index+1<t?.waypoint_count && t?.landed_state===1 &&
    t?.ground_confirmed && t?.landed_state_age_ms!==null &&
    t?.landed_state_age_ms<=1500 && t?.heartbeat_age_ms!==null &&
    (c.heartbeat_timeout_ms===0 || t?.heartbeat_age_ms<=c.heartbeat_timeout_ms) &&
    t?.position_age_ms!==null && t?.position_age_ms<=c.position_timeout_ms;
  document.getElementById('resume-btn').disabled=!canResume;
  set('resume-note',canResume?'确认现场允许再次起飞后，点击按钮由 STM32 按正常预检解锁并飞往下一航点。':'等待板上配置生效、飞控链路和已落地状态确认。');
  set('waypoint-progress',t?`${index+1} / ${points.length}`:`1 / ${points.length}`);
  set('estimate-status',estimatorState(t));
  if(s.safety?.fault)set('estimate-status',`保护已锁定：${s.safety.message}；高度差 ${fixed(s.safety.height_error)} m`);
  set('relative-xyz',t?`${fixed(t.relative_x)}, ${fixed(t.relative_y)}, ${fixed(t.relative_up)} m`:'—');
  set('target-xyz',`${fixed(target.x_m)}, ${fixed(target.y_m)}, ${fixed(target.up_m)} m`);
  set('setpoint-xyz',t?`${fixed(t.setpoint_x)}, ${fixed(t.setpoint_y)}, ${fixed(t.setpoint_up)} m`:'—');
  set('ages',t?`${t.heartbeat_age_ms??'—'} / ${t.position_age_ms??'—'} ms`:'—');
  set('last-status',t?.last_status||'—');
  drawMap(t,points,index);
}
function drawMap(t,points,index){const canvas=document.getElementById('xy-canvas');if(!canvas)return;const rect=canvas.getBoundingClientRect();const dpr=devicePixelRatio||1;canvas.width=Math.max(1,rect.width*dpr);canvas.height=Math.max(1,rect.height*dpr);const ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);const w=rect.width,h=rect.height,cx=w/2,cy=h/2;const radius=Math.min(w,h)*.37;const lim=Math.max(2,...points.flatMap(p=>[Math.abs(p.x_m),Math.abs(p.y_m)]),Math.abs(t?.relative_x||0),Math.abs(t?.relative_y||0));const scale=radius/lim;ctx.strokeStyle='#dce9e8';ctx.lineWidth=1;ctx.beginPath();ctx.moveTo(cx,12);ctx.lineTo(cx,h-12);ctx.moveTo(12,cy);ctx.lineTo(w-12,cy);ctx.stroke();ctx.font='11px system-ui';ctx.fillStyle='#a4b4b7';ctx.fillText('本地 X',cx+8,22);ctx.fillText('本地 Y',w-50,cy-9);function point(x,y,color,size){ctx.fillStyle=color;ctx.beginPath();ctx.arc(cx+y*scale,cy-x*scale,size,0,Math.PI*2);ctx.fill();}ctx.strokeStyle='#d8a85d';ctx.beginPath();ctx.moveTo(cx,cy);for(const p of points)ctx.lineTo(cx+p.y_m*scale,cy-p.x_m*scale);ctx.stroke();points.forEach((p,i)=>point(p.x_m,p.y_m,i===index?'#e3ac57':'#bccbca',i===index?7:5));if(t)point(t.relative_x,t.relative_y,'#2a9188',7);ctx.strokeStyle='#afc8c5';ctx.beginPath();ctx.arc(cx,cy,3,0,Math.PI*2);ctx.stroke();}
function updateTelemetry(s){
  updateRecording(s.recording,s.connected);
  updateFlashRecording(s);
  const t=s.telemetry;
  if(!t)return;
  const map={
    'rx-bytes':count(t.rx_bytes),'rx-frames':count(t.rx_frames),
    'rx-positions':count(t.rx_positions),'rx-statuses':count(t.rx_statuses),
    'ned-x':`${fixed(t.x,3)} m`,'ned-y':`${fixed(t.y,3)} m`,'ned-z':`${fixed(t.z,3)} m`,
    'home-xyz':`${fixed(t.home_x,3)}, ${fixed(t.home_y,3)}, ${fixed(t.home_z,3)} m`,
    'rel-xyz':`${fixed(t.relative_x,3)}, ${fixed(t.relative_y,3)}, ${fixed(t.relative_up,3)} m`,
    'set-xyz':`${fixed(t.setpoint_x,3)}, ${fixed(t.setpoint_y,3)}, ${fixed(t.setpoint_up,3)} m`,
    'imu-accel':t.imu_age_ms===null?'—':`${fixed(t.imu_accel_m_s2,2)} m/s²`,
    'imu-age':t.imu_age_ms===null?'—':`${t.imu_age_ms} ms`,
    'impact-skip-count':count(t.impact_skip_count),
    'impact-hold-state':t.impact_hold_active?(t.impact_braking?'制动中':'已锁定刹停位置'):'未触发',
    'impact-hold-count':count(t.impact_hold_count),
    'sysid':t.target_sysid||'—','arm-state':t.armed?'已解锁':'未解锁',
    'offboard-state':t.offboard?'Offboard':'其他模式',
    'waypoint-state':`${t.waypoint_index+1} / ${t.waypoint_count}`,
    'mode-count':count(t.mode_request_count),
    'mode-ack':t.mode_ack_age_ms===null?'—':t.last_mode_ack_result,
    'ack-result':t.rx_arm_acks?t.last_arm_ack_result:'—',
    'ack-age':t.arm_ack_age_ms===null?'—':`${t.arm_ack_age_ms} ms`,
    'estimator-flags':t.estimator_age_ms===null?'—':`0x${t.estimator_flags.toString(16).toUpperCase()}`,
    'estimator-valid':estimatorState(t),
    'safety-state':s.safety?.message||'—',
    'safety-height':s.safety?`${fixed(s.safety.measured_up)} m`:'—',
    'safety-error':s.safety?`${fixed(s.safety.height_error)} m`:'—',
    'safety-time':s.safety?.fault?`${fixed(s.safety.fault_ms/1000,3)} s`:'未触发',
    'estimator-age':t.estimator_age_ms===null?'—':`${t.estimator_age_ms} ms`,
    'last-msgid':t.last_rx_msgid,'uart-error':uartErrorState(t.uart_error_code),
  };
  for(const [id,v] of Object.entries(map))set(id,v);
  set('status-text',t.last_status||'尚未收到 STATUSTEXT');
}
function updateDebug(s){set('debug-link',(s.link_connected||s.connected)?'已连接':'未连接');set('debug-running',s.running?'运行中':s.connected?'遥测未更新':'待确认');set('debug-applied',s.applied?'已应用':'待确认');set('debug-uptime',s.telemetry?`${(s.telemetry.now_ms/1000).toFixed(1)} s`:'—');set('debug-rx',s.telemetry?`${count(s.telemetry.rx_heartbeats)} / ${count(s.telemetry.rx_positions)}`:'—');}
function fillForm(config){
  const form=document.getElementById('config-form');
  if(!form||dirty)return;
  const configKey=JSON.stringify(config);
  if(configKey===renderedConfigKey)return;
  // Preserve the native dropdown and any field currently being edited.
  // A server-side config change will appear after the field loses focus.
  if(form.contains(document.activeElement))return;
  for(const [name] of groups.flatMap(g=>g.fields))form.elements[name].value=config[name];
  form.elements.auto_arm.checked=config.auto_arm;
  form.elements.takeoff_protection_enabled.checked=config.takeoff_protection_enabled;form.elements.takeoff_confirmation_enabled.checked=config.takeoff_confirmation_enabled;
  form.elements.first_action.value=config.waypoint_actions[0];
  document.getElementById('waypoint-list').innerHTML=config.extra_waypoints.map((p,i)=>waypointRow(p,config.waypoint_actions[i+1],i+2)).join('');
  renderedConfigKey=configKey;
  set('save-state','与项目配置一致');
}
async function poll(){try{const response=await fetch('/api/state',{cache:'no-store'});if(!response.ok)throw Error(`HTTP ${response.status}`);latest=await response.json();if(latest.capabilities)serverCapabilities=latest.capabilities;updateBanner(latest);if(route==='/')updateOverview(latest);if(route==='/settings')fillForm(latest.config);if(route==='/telemetry')updateTelemetry(latest);if(route==='/debug')updateDebug(latest);}catch(e){updateBanner({connected:false,reason:`网页服务异常：${e.message}`});}}

const form=document.getElementById('config-form');
if(form){
  const markDirty=()=>{dirty=true;set('save-state','有未保存的修改');};
  const renumber=()=>document.querySelectorAll('#waypoint-list .waypoint-row').forEach((row,i)=>{row.querySelector('.waypoint-badge').textContent=i+2;row.querySelector('strong').textContent=`航点 ${i+2}`;row.querySelector('.remove-waypoint').setAttribute('aria-label',`删除航点 ${i+2}`);});
  form.addEventListener('input',markDirty);form.addEventListener('change',markDirty);
  document.getElementById('add-waypoint').addEventListener('click',()=>{const list=document.getElementById('waypoint-list');if(list.children.length>=7){showToast('最多添加 7 个后续航点');return;}list.insertAdjacentHTML('beforeend',waypointRow({x_m:0,y_m:0,up_m:0.3},'next',list.children.length+2));markDirty();});
  document.getElementById('waypoint-list').addEventListener('click',ev=>{const button=ev.target.closest('.remove-waypoint');if(!button)return;button.closest('.waypoint-row').remove();renumber();markDirty();});
  form.addEventListener('submit',async ev=>{ev.preventDefault();const config={...latest.config};for(const [name,unit] of groups.flatMap(g=>g.fields).map(f=>[f[0],f[2]])){const raw=form.elements[name].value;config[name]=((unit==='ms'&&name!=='vis_latency_ms')||visionIntegerFields.has(name))?Number.parseInt(raw,10):Number(raw);}config.auto_arm=form.elements.auto_arm.checked;config.takeoff_protection_enabled=form.elements.takeoff_protection_enabled.checked;config.takeoff_confirmation_enabled=form.elements.takeoff_confirmation_enabled.checked;const button=document.getElementById('save-btn');button.disabled=true;try{const rows=[...document.querySelectorAll('#waypoint-list .waypoint-row')];config.extra_waypoints=rows.map((row,index)=>{const values=['.wp-x','.wp-y','.wp-up'].map(selector=>Number(row.querySelector(selector).value));if(values.some(v=>!Number.isFinite(v)))throw Error(`航点 ${index+2} 坐标无效`);return {x_m:values[0],y_m:values[1],up_m:values[2]};});config.waypoint_actions=[form.elements.first_action.value,...rows.map(row=>row.querySelector('select').value)];if(['land_rearm','land_wait','fly_through','fly_through_impact_skip','fly_through_impact_hold'].includes(config.waypoint_actions.at(-1)))throw Error('最后一个航点不能选择“再解锁”或“直通下一点”');const response=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json','X-Flight-Token':token},body:JSON.stringify(config)});const result=await response.json();if(!response.ok)throw Error(result.error||'保存失败');dirty=false;set('save-state',result.written_to_ram?'已保存，等待 MCU 确认':'已保存到代码，板上待同步');showToast(result.message);await poll();}catch(e){showToast(e.message);}finally{button.disabled=false;}});
}
const buildButton=document.getElementById('build-btn');if(buildButton)buildButton.addEventListener('click',async()=>{buildButton.disabled=true;set('build-output','正在构建 Debug 固件…');try{const response=await fetch('/api/build',{method:'POST',headers:{'X-Flight-Token':token},body:''});const result=await response.json();set('build-output',result.output||result.error||'构建没有输出');showToast(result.ok?'构建成功；使用 VS Code 调试入口烧录后再继续运行。':result.error||'构建失败，请查看输出');}catch(e){set('build-output',e.message);showToast(e.message);}finally{buildButton.disabled=false;await poll();}});
const resumeButton=document.getElementById('resume-btn');if(resumeButton)resumeButton.addEventListener('click',async()=>{resumeButton.disabled=true;try{const response=await fetch('/api/resume',{method:'POST',headers:{'X-Flight-Token':token},body:''});const result=await response.json();if(!response.ok)throw Error(result.error||'继续任务失败');showToast(result.message);}catch(e){showToast(e.message);}finally{await poll();}});

if(isAnalysisRoute()){set('link-text','源码快照 · 只读分析');document.querySelector('footer').textContent='基于项目源码的静态分析快照 · 每个节点附来源位置 · 可展开、搜索并查看源码详情';document.title=`${titles[route]} · Flight Local`;}else (async()=>{try{const response=await fetch('/api/bootstrap',{cache:'no-store'});const bootstrap=await response.json();token=bootstrap.token;serverCapabilities=bootstrap.capabilities||{};await poll();setInterval(poll,2000);}catch(e){showToast(`连接本地网页服务失败：${e.message}`);}})();

function isAnalysisRoute(){return route==='/constraints'||route==='/logic';}

function recordingPanel(){return `<section class="card recording-panel"><div><h2>记录与导出 MAVLink</h2><p class="small-note">保存飞控发给 STM32 的原始数据与解析结果，下载一个 ZIP 后可直接发来检查。电脑需保持 J-Link 和网页服务连接；记录开始后可切换页面。</p></div><div class="recording-actions"><label>自动停止时间 <input id="record-duration" type="number" min="5" max="600" step="1" value="60" aria-label="记录秒数"> 秒</label><button id="record-start" class="button primary" disabled>开始记录</button><button id="record-stop" class="button" disabled>停止记录</button><a id="record-download" class="button" href="/api/mavlink-recording/download" hidden>下载日志包</a></div><div id="record-state" class="codebox" role="status">等待连接状态…</div><p class="small-note">首次使用需重新构建并烧录 STM32。此文件检查“飞控→STM32”接收；视觉模块到飞控的另一条链路需另行记录。</p></section>`;}

function updateRecording(info,connected=latest?.connected){
  if(!document.getElementById('record-state'))return;
  if(serverCapabilities?.mavlink_recording!==true){
    for(const id of ['record-start','record-stop','record-duration'])document.getElementById(id).disabled=true;
    document.getElementById('record-download').hidden=true;
    set('record-state',serviceRestartMessage());
    return;
  }
  info=info||{phase:'idle',message:'尚未开始记录'};
  const active=['recording','stopping','finalizing'].includes(info.phase);
  document.getElementById('record-start').disabled=active||!connected||!token;
  document.getElementById('record-stop').disabled=info.phase!=='recording';
  document.getElementById('record-duration').disabled=active;
  document.getElementById('record-download').hidden=!info.download_ready;
  const metrics=info.session_id?`\n已记录 ${info.elapsed_s||0} / ${info.duration_s} 秒 · 原始数据 ${count(info.raw_bytes)} B · 一致 ${count(info.matched_frames)} 帧 · 不一致 ${count(info.mismatched_frames)} 帧 · 缺口 ${count(info.capture_gaps)} 次`:'';
  set('record-state',(info.message||'尚未开始记录')+metrics);
}

async function recordingAction(action){
  if(serverCapabilities?.mavlink_recording!==true){showToast(serviceRestartMessage());return;}
  const button=document.getElementById(`record-${action}`);button.disabled=true;
  try{
    const duration=Number(document.getElementById('record-duration').value);
    if(action==='start'&&(!Number.isInteger(duration)||duration<5||duration>600))throw Error('记录时长应为 5～600 秒');
    const response=await fetch(`/api/mavlink-recording/${action}`,{method:'POST',headers:{'Content-Type':'application/json','X-Flight-Token':token},body:JSON.stringify(action==='start'?{duration_s:duration}:{})});
    const result=await response.json();if(!response.ok)throw Error(result.error||'记录操作失败');
    updateRecording(result);showToast(result.message);
  }catch(e){showToast(e.message);}finally{await poll();}
}

document.getElementById('record-start')?.addEventListener('click',()=>recordingAction('start'));
document.getElementById('record-stop')?.addEventListener('click',()=>recordingAction('stop'));

function flashPanel(){return `<section class="card recording-panel"><h2>板内 Flash 记录 · 断电保留</h2><p class="small-note">STM32 自己保存原始数据与解析结果，开始后可断开电脑，但需保持 STM32 供电。日志区 128 KiB，写满停止，不循环覆盖；飞控解锁后再上锁时会自动保存结尾。重新上电保留旧日志。</p><div class="recording-actions"><button id="flash-start" class="button primary" disabled>清空旧日志并开始板内记录</button><button id="flash-stop" class="button" disabled>停止并保存</button><a id="flash-download" class="button" href="/api/mavlink-flash/download" hidden>下载板内日志</a></div><div id="flash-state" class="codebox" role="status">等待板内日志状态…</div><p class="small-note">首次使用需烧录新 STM32 固件。清空前先拆桨、关闭首次自动解锁并应用，确认飞控未解锁；该按钮会删除上一份板内日志。下载时重新接回 J-Link 即可。</p></section>`;}

function updateFlashRecording(s){
  if(!document.getElementById('flash-state'))return;
  if(serverCapabilities?.mavlink_flash!==true){
    document.getElementById('flash-start').disabled=true;
    document.getElementById('flash-stop').disabled=true;
    document.getElementById('flash-download').hidden=true;
    set('flash-state',serviceRestartMessage());
    return;
  }
  const f=s.flash_recording,t=s.telemetry;
  const ready=s.connected&&s.running&&s.applied&&f?.available&&!f.read_only;
  const safe=ready&&!s.config.auto_arm&&!t?.armed&&t?.heartbeat_age_ms!==null&&t?.heartbeat_age_ms<=1000;
  document.getElementById('flash-start').disabled=!safe||f?.active||!token;
  document.getElementById('flash-stop').disabled=!ready||![2,8].includes(f?.phase)||!token;
  document.getElementById('flash-download').hidden=!(f?.available&&!f.active&&f.write_offset>=40);
  let text=f?.message||s.reason||(s.connected?'网页服务未返回板内日志状态，请重启网页服务后刷新。':'等待调试连接，请查看页面顶部的连接提示。');
  if(f?.available){
    text+=`\n已保存 ${f.record_bytes===null?'待读取':count(f.record_bytes)} B / 128 KiB · 缓存缺口 ${f.lost_bytes===null?'待读取':count(f.lost_bytes)} B`;
    if(f.tail_incomplete)text+='\n末尾写入未完成，下载时保留已通过校验的部分。';
    if(f.command_result)text+=`\n最近指令状态：${({1:'未满足清空条件',2:'写入错误',3:'记录尚未结束',4:'写入耗时超限，已停止'})[f.command_result]||f.command_result}`;
  }
  if(ready&&!f.active&&!safe)text+=s.config.auto_arm?'\n“首次自动解锁”当前开启，请先在飞行参数页关闭并保存应用，才能初始化日志区。':'\n清空前须确认飞控未解锁且心跳正常。';
  set('flash-state',text);
}

async function flashAction(action){
  if(serverCapabilities?.mavlink_flash!==true){showToast(serviceRestartMessage());return;}
  document.getElementById(`flash-${action}`).disabled=true;
  try{
    const response=await fetch(`/api/mavlink-flash/${action}`,{method:'POST',headers:{'X-Flight-Token':token},body:''});
    const result=await response.json();if(!response.ok)throw Error(result.error||'板内记录操作失败');
    showToast(result.message);
  }catch(e){showToast(e.message);}finally{await poll();}
}
document.getElementById('flash-start')?.addEventListener('click',()=>flashAction('start'));
document.getElementById('flash-stop')?.addEventListener('click',()=>flashAction('stop'));
function serviceRestartMessage(){return '网页服务仍是旧版本，尚未加载日志接口。请停止并重新启动“Web: 启动本地飞行控制台”，然后刷新页面；仅刷新浏览器不能更新网页服务。';}
function analysisPage(view){const constraints=view==='constraints';return `${heading('代码静态分析',constraints?'代码限制':'业务逻辑',constraints?'按模块、函数和分支查看校验、边界、异常与条件限制，点击节点可查看来源。':'沿初始化、消息收发、状态机和任务执行链路查看逻辑层次与调用关系。')}<iframe class="analysis-frame" src="/code-analysis.html?view=${view}&amp;embedded=1" title="${constraints?'代码限制树与源码详情':'业务逻辑树与源码详情'}"></iframe>`;}
