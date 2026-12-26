(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const joints = [
    {id:1,name:"Base · MG996R",channel:0},
    {id:2,name:"Shoulder · MG995",channel:1},
    {id:3,name:"Elbow · MG996R",channel:3},
    {id:4,name:"Wrist 1 · SG90",channel:7},
    {id:5,name:"Wrist 2 · SG90",channel:8},
    {id:6,name:"Gripper · SG90",channel:15}
  ];
  let angles = joints.map(()=>90);
  let sock=null, serialPort=null, reader=null, writer=null, link=null, connecting=false;
  let generation=0, writes=Promise.resolve(), armed=false, ready=false, stopped=false;
  let ip=localStorage.getItem("omarm_ip")||"192.168.4.1";
  let port=localStorage.getItem("omarm_port")||"81", toastTimer, sequenceStop=false, running=false;
  let positions=[];
  let mode=localStorage.getItem("omarm_mode")==="simulation"?"simulation":"hardware";
  let rosUrl=localStorage.getItem("omarm_rosbridge_url")||"ws://localhost:9090";
  let rosTopic=localStorage.getItem("omarm_ros_topic")||"/joint_commands";
  let rosSock=null, rosConnected=false, rosAdvertised=false;
  const isSim=()=>mode==="simulation";
  const rosJointNames=joints.map(j=>"joint"+j.id);
  const degToRad=deg=>Number(((normalize(deg)-90)*Math.PI/180).toFixed(4));
  try { const saved=JSON.parse(localStorage.getItem("omarm_bench_positions")||"[]");
    if(Array.isArray(saved)) positions=saved.filter(p=>p&&typeof p.name==="string"&&Array.isArray(p.angles)&&p.angles.length===6);
  } catch {}
  const wsUrl=()=>`ws://${ip}:${port}/`;
  const normalize=v=>Math.max(0,Math.min(180,Math.round(Number(v)||0)));
  const escapeHtml=s=>String(s).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]));
  function notify(message){const t=$("toast");t.textContent=message;t.classList.add("show");clearTimeout(toastTimer);toastTimer=setTimeout(()=>t.classList.remove("show"),3500);}
  function store(){localStorage.setItem("omarm_bench_positions",JSON.stringify(positions));}
  function renderMotors(){
    $("motorList").innerHTML=joints.map((j,i)=>`<div class="motor-row"><div class="motor-name"><b>J${j.id}</b><small>${j.name} · CH ${j.channel}</small></div><div class="motor-input"><input aria-label="Joint ${j.id} nominal test value" data-joint="${i}" type="range" min="0" max="180" value="${angles[i]}"></div><div class="angle-box" id="angle${i}">${angles[i]}</div></div>`).join("");
    $("motorList").querySelectorAll("input").forEach(el=>{
      el.oninput=()=>{const i=Number(el.dataset.joint);angles[i]=Number(el.value);$("angle"+i).textContent=angles[i];};
      el.onchange=()=>{const i=Number(el.dataset.joint);
        if(isSim()){
          if(!rosConnected){notify("Local preview only. Connect to ROS 2 / Gazebo.");return;}
          sendRosJointCommand(angles);
          return;
        }
        if(!link){notify("Local preview only.");return;}
        if(!ready||!armed){notify("Disarmed: type ARM in USB Serial Monitor after safety checks.");send({type:"getState"});return;}
        send({type:"setJoint",joint:joints[i].id,channel:joints[i].channel,angle:angles[i]});
      };
    });
  }
  function updateAngles(next){
    angles=next.map(normalize);
    joints.forEach((j,i)=>{const el=document.querySelector(`[data-joint="${i}"]`);if(el)el.value=angles[i];$("angle"+i).textContent=angles[i];});
  }
  function renderConnection(){
    const sim=isSim();
    const online=sim?rosConnected:!!link;
    const label=sim?"ROS 2 / Gazebo":(link==="bt"?"Bluetooth SPP":"Wi-Fi WebSocket");
    $("modeSelect").value=mode;
    $("modeSelect").disabled=online||connecting;
    $("transportSelect").style.display=sim?"none":"";
    $("transportSelect").disabled=online||connecting;
    $("connectionPill").classList.toggle("connected",online);
    $("sideDot").classList.toggle("connected",online);
    $("connectionText").textContent=connecting?"Connecting…":online?label+" connected":"Not connected";
    $("sideConnection").textContent=online?(sim?"ROS 2 / Gazebo Connected":"ESP32 Connected"):"Disconnected";
    $("sideIp").textContent=sim?rosUrl:(link==="bt"?"OmArmZero":wsUrl());
    $("connectBtn").textContent=online||connecting?"Disconnect":"Connect";
    $("armStatus").textContent=sim?(online?"Gazebo Simulation Active":"Not connected"):(!online?"Not connected":!ready?"Waiting for PCA9685 status":stopped?"Stop latched":armed?"Armed · bench only":"Disarmed");
    $("armStatusSub").textContent=sim?"ROS 2 rosbridge JointState commands":"Nominal test values, not measured positions";
    $("linkStatus").textContent=online?label+" active":"Disconnected";
    $("modeBadge").textContent=sim?(online?"GAZEBO":"SIM"):(online?"BENCH":"LOCAL");
    $("controlHint").textContent=sim?(online?"Connected to ROS 2 / Gazebo. Sliders publish JointState commands.":"Connect to rosbridge WebSocket to control the simulated arm in Gazebo."):(online?(armed?"Each slider sends a 600 ms pulse; no position feedback.":"Check servo power and wiring, then type ARM in USB Serial Monitor."):"Local preview. Connect to test one unloaded servo at a time.");
    $("homeBtn").disabled=sim?false:online; $("resetBtn").disabled=sim?false:online;
  }
  function receive(line){
    let msg;try{msg=JSON.parse(line);}catch{return;}
    if(msg.type==="state" && Array.isArray(msg.angles)&&msg.angles.length===6){
      updateAngles(msg.angles);armed=msg.armed===true;ready=msg.ready===true;stopped=msg.stopped===true;renderConnection();
    } else if(msg.type==="joint" && Number.isInteger(msg.joint)&&msg.joint>=1&&msg.joint<=6){
      angles[msg.joint-1]=normalize(msg.angle);updateAngles(angles);
      notify(`J${msg.joint}: ${msg.pulseUs??""} µs command sent (not measured).`);
    } else if(msg.type==="error"){notify(msg.message||"ESP32 rejected command.");}
    else if(msg.type==="estop"){armed=false;renderConnection();notify("Software stop acknowledged.");}
  }
  function send(data){
    if(!link){notify("Connect to ESP32 first.");return false;}
    const message=JSON.stringify(data);
    if(link==="wifi"){
      if(sock?.readyState!==WebSocket.OPEN)return false;
      try{sock.send(message);return true;}catch{notify("Wi-Fi send failed.");return false;}
    }
    const w=writer, g=generation;
    writes=writes.then(async()=>{if(g===generation&&w===writer&&w)await w.write(new TextEncoder().encode(message+"\n"));})
      .catch(()=>{if(g===generation){notify("Bluetooth send failed.");disconnect();}});
    return true;
  }
  function sendRosJointCommand(targetAngles){
    if(!rosConnected||rosSock?.readyState!==WebSocket.OPEN){notify("Connect to ROS 2 / Gazebo first.");return false;}
    const msg={
      op:"publish",
      topic:rosTopic,
      msg:{
        header:{stamp:{sec:Math.floor(Date.now()/1000),nanosec:(Date.now()%1000)*1e6},frame_id:""},
        name:rosJointNames,
        position:targetAngles.map(degToRad),
        velocity:[],
        effort:[]
      }
    };
    try{rosSock.send(JSON.stringify(msg));return true;}
    catch{notify("ROS 2 rosbridge send failed.");return false;}
  }
  function rosDisconnect(){
    const s=rosSock;
    rosSock=null;rosConnected=false;
    if(s){
      if(rosAdvertised&&s.readyState===WebSocket.OPEN){
        try{s.send(JSON.stringify({op:"unadvertise",topic:rosTopic}));}catch{}
      }
      rosAdvertised=false;
      s.onopen=s.onmessage=s.onclose=s.onerror=null;
      try{s.close();}catch{}
    }
    rosAdvertised=false;
  }
  function rosConnect(g){
    try{
      const s=new WebSocket(rosUrl);rosSock=s;
      s.onopen=()=>{
        if(g!==generation)return;
        rosConnected=true;connecting=false;
        try{
          s.send(JSON.stringify({op:"advertise",topic:rosTopic,type:"sensor_msgs/msg/JointState"}));
          rosAdvertised=true;
        }catch{rosAdvertised=false;}
        renderConnection();
        notify("Connected to ROS 2 / Gazebo.");
      };
      s.onerror=()=>{if(g===generation)notify("ROS 2 rosbridge connection failed. Check URL and rosbridge_server.");};
      s.onclose=()=>{if(g===generation)disconnect();};
      setTimeout(()=>{if(g===generation&&connecting){notify("ROS 2 connection timed out.");disconnect();}},10000);
    }catch(e){notify(e.message||"Invalid rosbridge URL.");disconnect();}
  }
  async function disconnect(){
    const g=++generation;
    rosDisconnect();
    const s=sock,p=serialPort,r=reader,w=writer;
    sock=null;serialPort=null;reader=null;writer=null;link=null;connecting=false;armed=false;ready=false;stopped=false;
    if(s){s.onopen=s.onmessage=s.onclose=s.onerror=null;try{s.close();}catch{}}
    if(r){try{await r.cancel();}catch{}try{r.releaseLock();}catch{}}
    if(w){try{await writes;}catch{}try{w.releaseLock();}catch{}}
    if(p){try{await p.close();}catch{}}
    if(g===generation)renderConnection();
  }
  async function bluetoothConnect(g){
    if(!navigator.serial){throw Error("Use desktop Chrome/Edge at localhost for Bluetooth Classic.");}
    const p=await navigator.serial.requestPort();
    if(g!==generation)return;
    serialPort=p;await p.open({baudRate:115200});
    if(g!==generation){try{await p.close();}catch{}return;}
    writer=p.writable.getWriter();reader=p.readable.getReader();const r=reader;
    writes=Promise.resolve();link="bt";connecting=false;renderConnection();send({type:"getState"});
    const decoder=new TextDecoder();let buffer="";
    try{
      while(g===generation){const {value,done}=await r.read();if(done)break;
        buffer+=decoder.decode(value,{stream:true});let pos;
        while((pos=buffer.indexOf("\n"))!==-1){receive(buffer.slice(0,pos).trim());buffer=buffer.slice(pos+1);}
        if(buffer.length>4096)buffer="";
      }
    }catch{if(g===generation)notify("Bluetooth connection lost.");}
    finally{try{r.releaseLock();}catch{}if(g===generation)disconnect();}
  }
  async function connect(){
    if(link||rosConnected||connecting){await disconnect();return;}
    const g=++generation;connecting=true;renderConnection();
    if(isSim()){rosConnect(g);return;}
    if($("transportSelect").value==="bt"){
      try{await bluetoothConnect(g);}catch(e){if(g===generation){notify(e.message||"Bluetooth connection failed.");await disconnect();}}
      return;
    }
    try{
      const s=new WebSocket(wsUrl());sock=s;
      s.onopen=()=>{if(g!==generation)return;link="wifi";connecting=false;renderConnection();send({type:"getState"});};
      s.onmessage=e=>{if(g===generation)receive(e.data);};
      s.onerror=()=>{if(g===generation)notify("Wi-Fi connection failed. Check IP and network.");};
      s.onclose=()=>{if(g===generation)disconnect();};
      setTimeout(()=>{if(g===generation&&connecting){notify("Connection timed out.");disconnect();}},10000);
    }catch(e){notify(e.message);await disconnect();}
  }
  function renderPositions(){
    $("positionsList").innerHTML=positions.length?positions.map((p,i)=>`<div class="saved-item"><div><b>${escapeHtml(p.name)}</b><small>${p.angles.map((a,n)=>"J"+(n+1)+": "+normalize(a)).join(" · ")}</small></div><div class="saved-actions"><button class="btn btn-primary" data-action="load" data-index="${i}">Preview</button><button class="btn btn-soft" data-action="edit" data-index="${i}">Rename</button><button class="btn btn-soft" data-action="delete" data-index="${i}">Delete</button></div></div>`).join(""):'<div class="empty-state">No saved test values.</div>';
    $("positionsList").querySelectorAll("button").forEach(b=>b.onclick=()=>{
      const i=Number(b.dataset.index), p=positions[i];if(!p)return;
      if(b.dataset.action==="load"){if(link){notify("Disconnect for local pose preview.");return;}updateAngles(p.angles);notify("Local preview only.");}
      if(b.dataset.action==="delete"){positions.splice(i,1);store();renderPositions();}
      if(b.dataset.action==="edit"){const n=prompt("New name",p.name);if(n?.trim()){p.name=n.trim().slice(0,32);store();renderPositions();}}
    });
    $("sequenceList").innerHTML=positions.length?positions.map((p,i)=>`<label class="sequence-row"><input type="checkbox" value="${i}" ${i<2?"checked":""}><span>${escapeHtml(p.name)}</span></label>`).join(""):'<div class="empty-state">Save test values first.</div>';
  }
  document.querySelectorAll("[data-view]").forEach(b=>b.onclick=()=>{document.querySelectorAll(".view").forEach(v=>v.classList.toggle("active",v.id==="view-"+b.dataset.view));document.querySelectorAll("[data-view]").forEach(x=>x.classList.toggle("active",x.dataset.view===b.dataset.view));});
  $("modeSelect").onchange=async()=>{
    const nextMode=$("modeSelect").value==="simulation"?"simulation":"hardware";
    sequenceStop=true;
    mode=nextMode;
    localStorage.setItem("omarm_mode",mode);
    await disconnect();
    renderConnection();
  };
  $("connectBtn").onclick=()=>{sequenceStop=true;connect();};
  function settings(){$("espIp").value=ip;$("wsPort").value=port;$("rosbridgeUrl").value=rosUrl;$("rosTopic").value=rosTopic;$("settingsDialog").showModal();}
  $("settingsBtn").onclick=settings;$("topSettingsBtn").onclick=settings;
  $("saveSettingsBtn").onclick=e=>{
    const h=$("espIp").value.trim(),p=$("wsPort").value.trim(),rUrl=$("rosbridgeUrl").value.trim(),rTopic=$("rosTopic").value.trim();
    if(!/^[a-zA-Z0-9.-]+$/.test(h)||!/^\d+$/.test(p)||Number(p)<1||Number(p)>65535){e.preventDefault();notify("Enter a valid ESP32 host and port.");return;}
    if(!/^wss?:\/\/[^\s]+$/.test(rUrl)){e.preventDefault();notify("Enter a valid rosbridge WebSocket URL (ws:// or wss://).");return;}
    if(!/^\/[^\s]*$/.test(rTopic)){e.preventDefault();notify("Enter a valid ROS 2 topic starting with /.");return;}
    ip=h;port=p;rosUrl=rUrl;rosTopic=rTopic;
    localStorage.setItem("omarm_ip",ip);localStorage.setItem("omarm_port",port);
    localStorage.setItem("omarm_rosbridge_url",rosUrl);localStorage.setItem("omarm_ros_topic",rosTopic);
    if(link||rosConnected||connecting)disconnect();renderConnection();
  };
  $("savePositionBtn").onclick=()=>{const n=$("positionName").value.trim();if(!n){notify("Enter a name.");return;}positions.push({name:n.slice(0,32),angles:[...angles]});store();$("positionName").value="";renderPositions();notify("Nominal values saved.");};
  $("homeBtn").onclick=$("resetBtn").onclick=()=>{
    if(isSim()){const home=joints.map(()=>90);updateAngles(home);if(rosConnected)sendRosJointCommand(home);return;}
    if(!link)updateAngles(joints.map(()=>90));
  };
  $("estopBtn").onclick=()=>{
    sequenceStop=true;
    if(isSim()){notify(rosConnected?"Simulation sequence stopped.":"No simulation connected.");return;}
    if(link){send({type:"estop"});notify("Software stop requested; use physical cutoff for emergencies.");}else notify("No hardware connected.");
  };
  $("runSequenceBtn").onclick=async()=>{
    if((!isSim()&&link)||connecting||running){notify("Physical automation disabled; disconnect for local preview.");return;}
    const selected=[...$("sequenceList").querySelectorAll("input:checked")].map(x=>positions[Number(x.value)]).filter(Boolean);
    if(!selected.length){notify("Select saved values.");return;}
    running=true;sequenceStop=false;$("runSequenceBtn").disabled=true;$("stopSequenceBtn").disabled=false;
    for(const p of selected){
      if(sequenceStop||(!isSim()&&link)||connecting)break;
      updateAngles(p.angles);
      if(isSim()&&rosConnected){sendRosJointCommand(p.angles);$("sequenceStatus").textContent="Gazebo simulation: "+p.name;}
      else{$("sequenceStatus").textContent="Local preview: "+p.name;}
      await new Promise(r=>setTimeout(r,Number($("sequenceDelay").value)));
    }
    running=false;$("runSequenceBtn").disabled=false;$("stopSequenceBtn").disabled=true;$("sequenceStatus").textContent=sequenceStop?"Sequence stopped.":"Sequence complete.";
  };
  $("stopSequenceBtn").onclick=()=>{sequenceStop=true;};
  $("wsPort").value=port;renderMotors();renderPositions();renderConnection();
})();
