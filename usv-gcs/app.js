/* USV GCS — ROS 2 via rosbridge_server */
'use strict';

const MAX_LINEAR = 3.0;   // m/s (doit rester <= manual_max_linear du pilote simulé)
const MAX_ANGULAR = 0.8;
const COMMAND_HZ = 10;

let ros = null;
let topics = {};
let commandTimer = null;
let command = { linear: 0, angular: 0, label: 'ARRÊT' };
let lastGps = null;
let hasFix = false;
let boatDot = null;
let followBoat = true;
let boatMarker = null;
let headingLine = null;
let trackLine = null;
const track = [];
let isArmed = false;
let isGuided = false;

const $ = (id) => document.getElementById(id);
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

const map = L.map('map', { zoomControl: true, attributionControl: true }).setView([48.8566, 2.3522], 5);
const streetLayer = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 19, attribution: '&copy; OpenStreetMap contributors' }).addTo(map);
const satelliteLayer = L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}', { maxZoom: 19, attribution: 'Tiles &copy; Esri' });
L.control.layers({ 'OpenStreetMap': streetLayer, 'Satellite': satelliteLayer }, null, { collapsed: true }).addTo(map);
trackLine = L.polyline([], { color: '#42d6e9', weight: 4, opacity: .85 }).addTo(map);
// Points du LiDAR (/lidar/scan) : couche canvas dédiée, vidée à chaque balayage
const lidarLayer = L.layerGroup().addTo(map);
const lidarRenderer = L.canvas({ padding: 0.5 });
let lastLidarDraw = 0;
const LIDAR_REFRESH_MS = 500;
const LIDAR_MAX_POINTS = 360;

function setConnection(connected, text = connected ? 'Connecté' : 'Déconnecté') {
  $('connection-status').textContent = text;
  $('connection-dot').className = `status-dot ${connected ? 'online' : 'offline'}`;
  $('connect-btn').textContent = connected ? 'Déconnecter' : 'Connecter';
  $('ros-status').textContent = connected ? 'Lien ROS actif' : 'Aucun lien ROS actif';
}

function formatNumber(value, digits = 2) { return Number.isFinite(value) ? value.toFixed(digits) : '—'; }
function cardinal(degrees) { const points = ['N', 'NE', 'E', 'SE', 'S', 'SO', 'O', 'NO']; return Number.isFinite(degrees) ? points[Math.round(degrees / 45) % 8] : '—'; }

const OBSTACLE_DANGER_M = 1.0;   // rouge : arrêt/pivot imminent
const OBSTACLE_ALERT_M = 2.0;    // alerte (l'évitement AUTO démarre à 2.5 m)
const AVOIDANCE_LABELS = { clear: '', avoiding: ' · évitement en cours', blocked: ' · obstacle : arrêt', passing: ' · dépassement' };
let lastMissionNote = '';

function renderObstacle(data) {
  const el = $('obstacle-ahead');
  el.classList.remove('alert');
  el.style.color = '';
  if (!data.sensors_ok) {
    el.textContent = '—';
    el.title = `Capteurs ultrasons indisponibles : ${(data.stale || []).join(', ')}`;
    return;
  }
  const fmt = (v) => (Number.isFinite(v) ? v.toFixed(1) : `>${data.range_max}`);
  el.title = `Gauche ${fmt(data.left)} m · Centre ${fmt(data.center)} m · Droite ${fmt(data.right)} m`;
  if (!Number.isFinite(data.min)) { el.textContent = `>${data.range_max}`; return; }
  el.textContent = data.min.toFixed(1);
  if (data.min < OBSTACLE_DANGER_M) { el.classList.add('alert'); el.style.color = 'var(--red)'; }
  else if (data.min < OBSTACLE_ALERT_M) { el.classList.add('alert'); el.style.color = '#ffc857'; }
}

function renderMission(m) {
  if (m.mode === 'AUTO') {
    const dist = Number.isFinite(m.distance_m) ? ` · ${m.distance_m.toFixed(1)} m` : '';
    const text = m.note || `AUTO — WP ${m.wp_index}/${m.wp_total}${dist}${AVOIDANCE_LABELS[m.avoidance] || ''}`;
    $('service-status').textContent = text;
  } else if (m.note && m.note !== lastMissionNote) {
    $('service-status').textContent = m.note;
  }
  lastMissionNote = m.note || '';
}

// Projette un LaserScan (repère bateau : 0 = avant, + = gauche) sur la carte.
function renderLidar(scan) {
  const now = Date.now();
  if (now - lastLidarDraw < LIDAR_REFRESH_MS || !lastGps) return;
  lastLidarDraw = now;
  const heading = parseFloat($('heading').textContent);
  const headingDeg = Number.isFinite(heading) ? heading : 0;
  const ranges = scan.ranges || [];
  const step = Math.max(1, Math.ceil(ranges.length / LIDAR_MAX_POINTS));
  const mPerDegLat = 111320;
  const mPerDegLon = 111320 * Math.cos(lastGps.lat * Math.PI / 180);
  lidarLayer.clearLayers();
  let drawn = 0;
  // Si le scan a plus de LIDAR_MAX_POINTS faisceaux, on garde le PLUS PROCHE de chaque groupe
  // (jamais de saut de faisceaux : un obstacle fin ne doit pas disparaître de l'écran).
  for (let i = 0; i < ranges.length; i += step) {
    let best = Infinity, bestIdx = i;
    for (let k = i; k < Math.min(i + step, ranges.length); k++) {
      const r = ranges[k];                      // null/inf/NaN = rien en vue
      if (Number.isFinite(r) && r >= scan.range_min && r < scan.range_max && r < best) { best = r; bestIdx = k; }
    }
    if (!Number.isFinite(best)) continue;
    const angle = scan.angle_min + bestIdx * scan.angle_increment;       // rad, + = gauche
    const bearing = (headingDeg - angle * 180 / Math.PI) * Math.PI / 180; // cap compas, sens horaire
    const lat = lastGps.lat + (best * Math.cos(bearing)) / mPerDegLat;
    const lon = lastGps.lon + (best * Math.sin(bearing)) / mPerDegLon;
    L.circleMarker([lat, lon], { renderer: lidarRenderer, radius: 2, weight: 0, fillColor: '#ff5d5d', fillOpacity: 0.9, interactive: false }).addTo(lidarLayer);
    drawn += 1;
  }
  $('lidar-count') && ($('lidar-count').textContent = String(drawn));
}

function makeRosTopics() {
  topics.cmdVel = new ROSLIB.Topic({ ros, name: '/cmd_vel', messageType: 'geometry_msgs/msg/Twist' });
  topics.state = new ROSLIB.Topic({ ros, name: '/mavros/state', messageType: 'mavros_msgs/msg/State' });
  topics.battery = new ROSLIB.Topic({ ros, name: '/mavros/battery', messageType: 'sensor_msgs/msg/BatteryState' });
  topics.heading = new ROSLIB.Topic({ ros, name: '/mavros/global_position/compass_hdg', messageType: 'std_msgs/msg/Float64' });
  topics.global = new ROSLIB.Topic({ ros, name: '/mavros/global_position/global', messageType: 'sensor_msgs/msg/NavSatFix' });
  topics.velocity = new ROSLIB.Topic({ ros, name: '/mavros/global_position/local', messageType: 'nav_msgs/msg/Odometry' });
  topics.bathymetry = new ROSLIB.Topic({ ros, name: '/bathymetry/latest', messageType: 'std_msgs/msg/String' });
  topics.obstacle = new ROSLIB.Topic({ ros, name: '/obstacle/status', messageType: 'std_msgs/msg/String' });
  topics.mission = new ROSLIB.Topic({ ros, name: '/mission/status', messageType: 'std_msgs/msg/String' });
  topics.lidar = new ROSLIB.Topic({ ros, name: '/lidar/scan', messageType: 'sensor_msgs/msg/LaserScan', throttle_rate: 200, queue_length: 1 });
  topics.state.subscribe((msg) => {
    isArmed = !!msg.armed;
    isGuided = (msg.mode || '').toUpperCase() === 'GUIDED';
    $('flight-state').textContent = msg.armed ? 'Armé' : 'Désarmé';
    $('flight-mode').textContent = `Mode ${msg.mode || 'inconnu'}`;
    updateDirectionButtonsState();
  });
  topics.battery.subscribe((msg) => {
    const percentage = Number.isFinite(msg.percentage) && msg.percentage >= 0 ? msg.percentage * 100 : NaN;
    $('battery-percent').textContent = formatNumber(percentage, 0);
    $('battery-voltage').textContent = formatNumber(msg.voltage, 2);
  });
  topics.heading.subscribe((msg) => {
    const degrees = ((Number(msg.data) % 360) + 360) % 360;
    $('heading').textContent = formatNumber(degrees, 0);
    $('heading-cardinal').textContent = cardinal(degrees);
    if (lastGps) updateBoat(lastGps.lat, lastGps.lon, degrees);
  });
  topics.global.subscribe((msg) => {
    const lat = Number(msg.latitude), lon = Number(msg.longitude);
    if (!Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180) return;
    lastGps = { lat, lon };
    if (!hasFix) { hasFix = true; map.setView([lat, lon], 18); }   // zoom 5 par défaut : bateau invisible
    const heading = parseFloat($('heading').textContent);
    updateBoat(lat, lon, Number.isFinite(heading) ? heading : 0);
    $('gps-readout').textContent = `GPS : ${lat.toFixed(6)}, ${lon.toFixed(6)}`;
    $('last-update').textContent = `Dernière mise à jour : ${new Date().toLocaleTimeString('fr-FR')}`;
  });
  topics.velocity.subscribe((msg) => {
    const v = msg.twist?.twist?.linear;
    if (v) $('speed').textContent = formatNumber(Math.hypot(Number(v.x) || 0, Number(v.y) || 0), 2);
  });
  topics.bathymetry.subscribe((msg) => {
    try {
      const data = JSON.parse(msg.data);
      if (data.profondeur_m !== null) {
        $('sonar-depth').textContent = data.profondeur_m.toFixed(2);
      }
      if (data.points_enregistres !== null) {
        $('mapped-points').textContent = `${data.points_enregistres} points cartographiés`;
      }
    } catch (e) {
      console.error('Erreur parse /bathymetry/latest', e);
    }
  });
  // Distance minimale des 3 ultrasons (JSON publié par ultrasonic_to_laserscan).
  // JSON dédié (valeurs finies ou null) : pas de dépendance à la façon dont la version
  // de rosbridge sérialise les « inf » d'un LaserScan.
  topics.obstacle.subscribe((msg) => {
    try { renderObstacle(JSON.parse(msg.data)); } catch (e) { console.error('Erreur parse /obstacle/status', e); }
  });
  topics.lidar.subscribe((msg) => { try { renderLidar(msg); } catch (e) { console.error('Erreur rendu /lidar/scan', e); } });
  topics.mission.subscribe((msg) => {
    try { renderMission(JSON.parse(msg.data)); } catch (e) { console.error('Erreur parse /mission/status', e); }
  });
}

function updateBoat(lat, lon, headingDeg) {
  const position = [lat, lon];
  // Styles EN LIGNE : le marqueur reste visible même si style.css ne définit pas .boat-icon
  const boatHtml = '<div style="transform: rotate(' + headingDeg + 'deg); font-size: 28px; line-height: 30px; text-align: center; color: #ffc857; text-shadow: 0 0 3px #000, 0 0 6px #000;">▲</div>';
  const boatIcon = L.divIcon({ className: 'boat-icon', html: boatHtml, iconSize: [30, 30], iconAnchor: [15, 15] });
  if (!boatDot) boatDot = L.circleMarker(position, { radius: 6, color: '#000', weight: 2, fillColor: '#ffc857', fillOpacity: 1, interactive: false }).addTo(map);
  else boatDot.setLatLng(position);
  if (!boatMarker) boatMarker = L.marker(position, { icon: boatIcon, title: 'USV', zIndexOffset: 1000 }).addTo(map);
  else { boatMarker.setLatLng(position); boatMarker.setIcon(boatIcon); }
  if (!track.length || L.latLng(track[track.length - 1]).distanceTo(L.latLng(position)) > 1) { track.push(position); trackLine.setLatLngs(track); }
  const end = L.latLng(position), tip = L.latLng(end.lat + Math.cos(headingDeg * Math.PI / 180) * .00035, end.lng + Math.sin(headingDeg * Math.PI / 180) * .00035);
  if (!headingLine) headingLine = L.polyline([position, tip], { color: '#ffc857', weight: 3, opacity: .9 }).addTo(map); else headingLine.setLatLngs([position, tip]);
  if (followBoat) map.panTo(position, { animate: true, duration: .35 });
}

function publishCommand() {
  if (!topics.cmdVel) return;
  topics.cmdVel.publish(new ROSLIB.Message({ linear: { x: command.linear, y: 0, z: 0 }, angular: { x: 0, y: 0, z: command.angular } }));
}
function setCommand(linear, angular, label) {
  command.linear = clamp(linear, -MAX_LINEAR, MAX_LINEAR);
  command.angular = clamp(angular, -MAX_ANGULAR, MAX_ANGULAR);
  command.label = label;
  $('command-readout').textContent = label;
  $('command-values').textContent = `lin ${command.linear.toFixed(2)} m/s · ang ${command.angular.toFixed(2)} rad/s`;
  publishCommand();
}
function zeroCommand() { setCommand(0, 0, 'ARRÊT'); }

function updateDirectionButtonsState() {
  const enabled = ros && ros.isConnected && isArmed && isGuided;
  document.querySelectorAll('.direction-btn').forEach((btn) => {
    btn.disabled = !enabled;
  });
  if (enabled) {
    $('service-status').textContent = 'MODE MANUEL ACTIF — bateau armé et prêt aux commandes.';
  } else if (ros && ros.isConnected) {
    $('service-status').textContent = 'En attente : arme le bateau et passe en mode GUIDED pour activer les manettes.';
  }
}
function startCommand(linear, angular, label, button) {
  document.querySelectorAll('.direction-btn').forEach((el) => el.classList.remove('active'));
  button.classList.add('active');
  setCommand(linear, angular, label);
  clearInterval(commandTimer);
  commandTimer = setInterval(publishCommand, 1000 / COMMAND_HZ);
}
function stopCommand(button) { button.classList.remove('active'); clearInterval(commandTimer); commandTimer = null; zeroCommand(); }

document.querySelectorAll('.direction-btn').forEach((button) => {
  const start = (event) => { event.preventDefault(); startCommand(Number(button.dataset.linear), Number(button.dataset.angular), button.getAttribute('aria-label').toUpperCase(), button); };
  const stop = (event) => { event.preventDefault(); stopCommand(button); };
  button.addEventListener('pointerdown', start); button.addEventListener('pointerup', stop); button.addEventListener('pointercancel', stop); button.addEventListener('pointerleave', (event) => { if (event.buttons) stop(event); });
});

function callEmergencyMode() {
  zeroCommand();
  isGuided = false;
  updateDirectionButtonsState();
  if (!ros || !ros.isConnected) { $('service-status').textContent = 'Arrêt local publié ; ROS est déconnecté, service non appelé.'; return; }
  const service = new ROSLIB.Service({ ros, name: '/mavros/set_mode', serviceType: 'mavros_msgs/srv/SetMode' });
  service.callService(new ROSLIB.ServiceRequest({ base_mode: 0, custom_mode: 'HOLD' }), (result) => {
    if (result && result.mode_sent) $('service-status').textContent = 'ARRÊT actif — mode HOLD demandé avec succès.';
    else $('service-status').textContent = 'ARRÊT actif — réponse HOLD refusée ou non confirmée.';
  }, () => { $('service-status').textContent = 'ARRÊT actif — échec de l’appel /mavros/set_mode.'; });
}
$('emergency-stop').addEventListener('click', callEmergencyMode);
$('center-btn').addEventListener('click', () => { if (lastGps) map.setView([lastGps.lat, lastGps.lon], Math.max(map.getZoom(), 16)); });
$('follow-btn').addEventListener('click', () => { followBoat = !followBoat; $('follow-btn').textContent = followBoat ? 'Suivi ON' : 'Suivi OFF'; $('follow-btn').classList.toggle('active', followBoat); });

function activateManualMode() {
  if (!ros || !ros.isConnected) {
    $('service-status').textContent = 'Mode manuel impossible : ROS déconnecté.';
    return;
  }
  const modeSrv = new ROSLIB.Service({ ros, name: '/mavros/set_mode', serviceType: 'mavros_msgs/srv/SetMode' });
  const armSrv = new ROSLIB.Service({ ros, name: '/mavros/cmd/arming', serviceType: 'mavros_msgs/srv/CommandBool' });

  modeSrv.callService(new ROSLIB.ServiceRequest({ base_mode: 0, custom_mode: 'GUIDED' }), (modeResult) => {
    const modeOk = modeResult && modeResult.mode_sent;
    $('service-status').textContent = modeOk
      ? '/mavros/set_mode GUIDED : ACCEPTÉ — réarmement en cours…'
      : '/mavros/set_mode GUIDED : REJETÉ par ArduPilot (mode_sent=false).';
    if (modeOk) {
      isGuided = true;
      armSrv.callService(new ROSLIB.ServiceRequest({ value: true }), (armResult) => {
        const armOk = armResult && armResult.success;
        $('service-status').textContent = armOk
          ? '/mavros/cmd/arming : ACCEPTÉ — MODE MANUEL ACTIF, bateau armé et prêt aux commandes.'
          : '/mavros/cmd/arming : REJETÉ par ArduPilot (success=false).';
        isArmed = armOk;
        updateDirectionButtonsState();
      }, () => {
        $('service-status').textContent = '/mavros/cmd/arming : ÉCHEC de l’appel service.';
        isArmed = false;
        updateDirectionButtonsState();
      });
    } else {
      isGuided = false;
      isArmed = false;
      updateDirectionButtonsState();
    }
  }, () => {
    $('service-status').textContent = '/mavros/set_mode GUIDED : ÉCHEC de l’appel service.';
    isGuided = false;
    isArmed = false;
    updateDirectionButtonsState();
  });
}

function rechargeBatterieSim() {
  if (!ros || !ros.isConnected) {
    $('service-status').textContent = 'Recharge SIM impossible : ROS déconnecté.';
    return;
  }
  const service = new ROSLIB.Service({ ros, name: '/mavros/param/set', serviceType: 'mavros_msgs/srv/ParamSet' });
  service.callService(new ROSLIB.ServiceRequest({ param_id: 'SIM_BATT_CAP_MAH', value: { real: 10000.0 } }), (result) => {
    if (result && result.success) $('service-status').textContent = 'Batterie SIM réinitialisée à 100 % (SIM_BATT_CAP_MAH).';
    else $('service-status').textContent = 'Recharge SIM : paramètre SIM_BATT_CAP_MAH refusé.';
  }, () => { $('service-status').textContent = 'Recharge SIM : échec de l’appel /mavros/param/set.'; });
}

function connectRos() {
  if (ros?.isConnected) { ros.close(); return; }
  const url = $('rosbridge-url').value.trim() || `ws://${location.hostname || 'localhost'}:9090`;
  let host = location.hostname || 'localhost';
  try { host = new URL(url.replace(/^ws/, 'http')).hostname; } catch (e) { /* URL saisie invalide : on garde l'hôte de la page */ }
  setConnection(false, 'Connexion…');
  ros = new ROSLIB.Ros({ url });
  ros.on('connection', () => {
    setConnection(true);
    makeRosTopics();
    activateManualMode();
    // Activer le flux caméra embarquée via web_video_server
    const feed = $('camera-feed');
    const placeholder = $('camera-placeholder');
    feed.src = `http://${host}:8081/stream?topic=/camera/image_raw`;
    feed.style.display = 'block';
    placeholder.style.display = 'none';
    $('camera-status').textContent = 'En ligne';
    $('camera-status').style.color = 'var(--green)';
  });
  ros.on('error', (error) => { console.error('ROS bridge error', error); setConnection(false, 'Erreur'); });
  ros.on('close', () => {
    isArmed = false;
    isGuided = false;
    setConnection(false);
    topics = {};
    clearInterval(commandTimer);
    commandTimer = null;
    zeroCommand();
    updateDirectionButtonsState();
    // Masquer le flux caméra à la déconnexion
    const feed = $('camera-feed');
    const placeholder = $('camera-placeholder');
    if (feed) { feed.src = ''; feed.style.display = 'none'; }
    if (placeholder) placeholder.style.display = 'block';
    $('camera-status').textContent = 'Hors ligne';
    $('camera-status').style.color = '';
  });
}
if (location.hostname) $('rosbridge-url').value = `ws://${location.hostname}:9090`;
$('connect-btn').addEventListener('click', connectRos);
$('manual-mode-btn').addEventListener('click', activateManualMode);
$('recharge-batt-btn').addEventListener('click', rechargeBatterieSim);
$('rosbridge-url').addEventListener('keydown', (event) => { if (event.key === 'Enter') connectRos(); });
window.addEventListener('beforeunload', () => { zeroCommand(); if (ros) ros.close(); });
setConnection(false);

// --- MODULE MISSION AUTOMATIQUE (WAYPOINTS AU CLIC + MODE AUTO) ---
let missionWaypoints = [];
let wpMarkers = [];
let wpPolyline = null;

// Permettre de poser des waypoints en cliquant sur la carte
setTimeout(() => {
  if (typeof map !== 'undefined') {
    wpPolyline = L.polyline([], { color: '#10b981', weight: 3, dashArray: '6, 6' }).addTo(map);
    map.on('click', (e) => {
      const { lat, lng } = e.latlng;
      missionWaypoints.push({ lat, lng });
      const idx = missionWaypoints.length;
      const marker = L.circleMarker([lat, lng], {
        radius: 7, color: '#ffffff', weight: 2, fillColor: '#10b981', fillOpacity: 1
      }).bindTooltip(`WP ${idx}`, { permanent: true, direction: 'top' }).addTo(map);
      wpMarkers.push(marker);
      wpPolyline.addLatLng([lat, lng]);
      $('clear-wp-btn').textContent = `Effacer WP (${idx})`;
      $('service-status').textContent = `Waypoint ${idx} ajouté (${lat.toFixed(5)}, ${lng.toFixed(5)})`;
    });
  }
}, 500);

$('clear-wp-btn').addEventListener('click', () => {
  missionWaypoints = [];
  wpMarkers.forEach(m => map.removeLayer(m));
  wpMarkers = [];
  if (wpPolyline) wpPolyline.setLatLngs([]);
  $('clear-wp-btn').textContent = 'Effacer WP (0)';
  $('service-status').textContent = 'Waypoints effacés.';
});

function executeArmAndAuto() {
  const modeSrv = new ROSLIB.Service({ ros, name: '/mavros/set_mode', serviceType: 'mavros_msgs/srv/SetMode' });
  const armSrv = new ROSLIB.Service({ ros, name: '/mavros/cmd/arming', serviceType: 'mavros_msgs/srv/CommandBool' });

  // 1) Armer d'abord
  armSrv.callService(new ROSLIB.ServiceRequest({ value: true }), (armResult) => {
    const armOk = armResult && armResult.success;
    $('service-status').textContent = armOk
      ? '/mavros/cmd/arming : ACCEPTÉ — passage en mode AUTO…'
      : 'Arming REJETÉ : impossible de lancer la mission AUTO.';
    if (armOk) {
      // 2) Puis passer en mode AUTO
      modeSrv.callService(new ROSLIB.ServiceRequest({ base_mode: 0, custom_mode: 'AUTO' }), (res) => {
        $('service-status').textContent = res && res.mode_sent
          ? 'MISSION AUTO EN COURS ! Le bateau suit la trajectoire.'
          : 'Mode AUTO REFUSÉ (aucune mission chargée ?).';
      }, () => { $('service-status').textContent = 'Échec de l\'appel /mavros/set_mode (AUTO).'; });
    }
  }, () => {
    $('service-status').textContent = 'Échec de l\'appel /mavros/cmd/arming.';
  });
}

function launchAutoMission() {
  if (!ros || !ros.isConnected) {
    $('service-status').textContent = 'Erreur : Connectez d’abord le WebSocket ROS.';
    return;
  }
  if (missionWaypoints.length === 0) {
    $('service-status').textContent = 'Lancement de la mission déjà chargée dans le Pixhawk...';
    executeArmAndAuto();
    return;
  }

  $('service-status').textContent = 'Envoi des waypoints au Pixhawk...';
  const startLat = lastGps ? lastGps.lat : missionWaypoints[0].lat;
  const startLon = lastGps ? lastGps.lon : missionWaypoints[0].lon;

  // Index 0 = Home, suivis des waypoints cliqués
  const wpList = [
    { frame: 3, command: 16, is_current: true, autocontinue: true, param1: 0, param2: 2, param3: 0, param4: 0, x_lat: startLat, y_long: startLon, z_alt: 0 },
    ...missionWaypoints.map(wp => ({
      frame: 3, command: 16, is_current: false, autocontinue: true, param1: 0, param2: 2, param3: 0, param4: 0, x_lat: wp.lat, y_long: wp.lng, z_alt: 0
    }))
  ];

  const pushSrv = new ROSLIB.Service({ ros, name: '/mavros/mission/push', serviceType: 'mavros_msgs/srv/WaypointPush' });
  pushSrv.callService(new ROSLIB.ServiceRequest({ start_index: 0, waypoints: wpList }), (res) => {
    if (!res || !res.success) {
      $('service-status').textContent = 'Échec de l’envoi des waypoints.';
      return;
    }
    $('service-status').textContent = `${missionWaypoints.length} waypoints chargés. Démarrage...`;
    executeArmAndAuto();
  });
}

$('auto-mission-btn').addEventListener('click', launchAutoMission);

// --- MODULE CONTRÔLE SIMULATION VIRTUELLE (temps accéléré) ---
function simControl(cmd) {
  const topic = new ROSLIB.Topic({ ros, name: '/simulation/control', messageType: 'std_msgs/msg/String' });
  topic.publish(new ROSLIB.Message({ data: JSON.stringify(cmd) }));
}

function setSimSpeedFactor(factor) {
  const sel = $('sim-speed');
  for (let i = 0; i < sel.options.length; i++) {
    if (Number(sel.options[i].value) === factor) {
      sel.selectedIndex = i;
      break;
    }
  }
}

// Incrémentation de la vitesse : 1 → 5 → 10 → 60 → 360 → boucle sur 1
const SIM_SPEED_STEPS = [1, 5, 10, 60, 360];
$('sim-speed-up').addEventListener('click', () => {
  const sel = $('sim-speed');
  const current = Number(sel.value);
  let next = SIM_SPEED_STEPS[0];
  for (let i = 0; i < SIM_SPEED_STEPS.length; i++) {
    if (SIM_SPEED_STEPS[i] === current) {
      next = SIM_SPEED_STEPS[(i + 1) % SIM_SPEED_STEPS.length];
      break;
    }
  }
  sel.value = next;
  simControl({ virtual_mode: true, speed_factor: next });
  $('sim-status').textContent = `Simulation ×${next}`;
  $('sim-status').style.color = 'var(--green)';
  $('service-status').textContent = `Vitesse simulation portée à ×${next}.`;
});

// Activer la simulation virtuelle avec le facteur sélectionné
$('sim-activate').addEventListener('click', () => {
  const factor = Number($('sim-speed').value || 1);
  simControl({ virtual_mode: true, speed_factor: factor });
  $('sim-status').textContent = `Simulation ×${factor}`;
  $('sim-status').style.color = 'var(--green)';
  $('service-status').textContent = `Simulation virtuelle activée (×${factor}) — le bateau se déplace sur la carte.`;
});

// Revenir au temps réel (désactive le mode virtuel, le pilote utilise odom/Gazebo)
$('sim-real-mode').addEventListener('click', () => {
  simControl({ virtual_mode: false });
  $('sim-status').textContent = 'Temps réel';
  $('sim-status').style.color = '';
  $('service-status').textContent = 'Mode temps réel rétabli — pilotage via Gazebo / odom.';
});

// Boutons villes prédéfinies (cap vers la ville en mode virtuel)
document.querySelectorAll('.city-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    const city = btn.dataset.city;
    simControl({ goto_city: city });
    $('service-status').textContent = `Cap vers ${city.charAt(0).toUpperCase() + city.slice(1)} en simulation virtuelle.`;
  });
});
