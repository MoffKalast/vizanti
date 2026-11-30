let rosbridgeModule = await import(`${base_url}/js/modules/rosbridge.js`);
let persistentModule = await import(`${base_url}/js/modules/persistent.js`);
let utilModule = await import(`${base_url}/js/modules/util.js`);
let StatusModule = await import(`${base_url}/js/modules/status.js`);

let rosbridge = rosbridgeModule.rosbridge;
let settings = persistentModule.settings;
let imageToDataURL = utilModule.imageToDataURL;
let Status = StatusModule.Status;

let img_pos_x = 0;
let img_pos_y = 1;
let last_natural_width = 400;
let last_natural_height = 250;

const clamp = (num, min, max) => Math.min(Math.max(num, min), max);
const vwToVh = vw => (vw * window.innerWidth) / window.innerHeight;

const SNAP_MARGIN = 10;

let topic = getTopic("{uniqueID}");
let status = new Status(
	document.getElementById("{uniqueID}_icon"),
	document.getElementById("{uniqueID}_status")
);

//persistent loading, so we don't re-fetch on every update
let stock_images = {};
stock_images["loading"] = await imageToDataURL("assets/img_loading.png");
stock_images["error"] = await imageToDataURL("assets/img_error.png");

let image_topic = undefined;
let listener = undefined;
let peer = undefined;
let stats_timer = undefined;
let last_stats = undefined;
let connection_id = 0;
let active_stream = undefined;
let stream_failed = false;
let stream_received = false;
let has_frame = false;
let managed_stream = false;
let stale = false;
let last_progress = 0;
let last_attempt = 0;
let active_throttle = undefined;
let throttle_timer = undefined;

let mode = undefined;
let streams = [];
let webrtc_available = false;

const RETRY_INTERVAL = 10000;

const PIPELINE_DESCRIPTIONS = {
	passthrough: "passthrough",
	repackage: "repackage without re-encoding",
	transcode: "transcode (CPU)"
};

const list_service = new ROSLIB.Service({
	ros : rosbridge.ros,
	name : "/vizanti/image_streams/list",
	serviceType : "vizanti_msgs/srv/ListImageStreams"
});

const start_service = new ROSLIB.Service({
	ros : rosbridge.ros,
	name : "/vizanti/image_streams/start",
	serviceType : "vizanti_msgs/srv/StartImageStream"
});

const selectionbox = document.getElementById("{uniqueID}_topic");
const webrtcbox = document.getElementById("{uniqueID}_webrtc");
const webrtc_note = document.getElementById("{uniqueID}_webrtc_note");
const rotationbox = document.getElementById("{uniqueID}_rotation");

const icon = document.getElementById("{uniqueID}_icon").getElementsByTagName('img')[0];
const canvas = document.getElementById('{uniqueID}_image');
const video = document.getElementById('{uniqueID}_video');
const imgpreview = document.getElementById('{uniqueID}_imgpreview');

const opacitySlider = document.getElementById('{uniqueID}_opacity');
const opacityValue = document.getElementById('{uniqueID}_opacity_value');
opacitySlider.addEventListener('input', () =>  {
	opacityValue.textContent = opacitySlider.value;
	saveSettings();
});

const widthSlider = document.getElementById('{uniqueID}_width');
const widthValue = document.getElementById('{uniqueID}_width_value');
widthSlider.addEventListener('input', () =>  {
	widthValue.textContent = widthSlider.value;
	saveSettings();
});

const text_resolution = document.getElementById("{uniqueID}_resolution");
const text_datasize = document.getElementById("{uniqueID}_datasize");
const text_rate = document.getElementById("{uniqueID}_rate");
const text_bandwidth = document.getElementById("{uniqueID}_bandwidth");
const text_compression = document.getElementById("{uniqueID}_compression");
const text_type = document.getElementById("{uniqueID}_type");
const text_frame = document.getElementById("{uniqueID}_frame");
const text_pipeline = document.getElementById("{uniqueID}_pipeline");

const COMPRESSION_TYPES = ["jpeg", "jpg", "png", "tiff", "webp", "rvl"];

let arrival_times = [];
let arrival_bytes = [];

function parseFormat(format){
	const lower = (format ?? "").toLowerCase();
	const encoding = lower.split(";")[0].trim();
	const compression = COMPRESSION_TYPES.find(type => lower.includes(type)) ?? "unknown";
	const is_depth = lower.includes("compresseddepth") || encoding.startsWith("16uc1") || encoding.startsWith("32fc1") || encoding.startsWith("16uc") && lower.includes("depth");
	return {encoding, compression, is_depth};
}

function formatBytes(bytes){
	if(bytes >= 1024 * 1024)
		return (bytes / (1024 * 1024)).toFixed(2)+" MB";

	if(bytes >= 1024)
		return (bytes / 1024).toFixed(1)+" kB";

	return bytes+" B";
}

function resetLiveData(){
	arrival_times = [];
	arrival_bytes = [];

	text_resolution.innerText = "Resolution: ?";
	text_datasize.innerText = "Data size: ?";
	text_rate.innerText = "Rate: ?";
	text_bandwidth.innerText = "Bandwidth: ?";
	text_compression.innerText = "Compression: ?";
	text_type.innerText = "Type: ?";
	text_frame.innerText = "Frame: ?";
}

function updateLiveData(msg, bytes){
	const info = parseFormat(msg.format);

	arrival_times.push(performance.now());
	arrival_bytes.push(bytes);

	if(arrival_times.length > 20){
		arrival_times.shift();
		arrival_bytes.shift();
	}

	text_datasize.innerText = "Data size: "+formatBytes(bytes);
	text_compression.innerText = "Compression: "+info.compression.toUpperCase();
	text_type.innerText = "Type: "+(info.is_depth ? "Depth" : (info.encoding.startsWith("mono") || info.encoding == "8uc1" ? "Grayscale" : "Color"))+(info.encoding == "" ? "" : " ("+info.encoding+")");
	text_frame.innerText = "Frame: "+(msg.header?.frame_id == "" ? "(empty)" : msg.header?.frame_id ?? "?");

	if(arrival_times.length > 1){
		const seconds = (arrival_times[arrival_times.length - 1] - arrival_times[0]) / 1000;
		const rate = (arrival_times.length - 1) / seconds;
		const mean_bytes = arrival_bytes.reduce((a, b) => a + b, 0) / arrival_bytes.length;
		text_rate.innerText = "Rate: "+rate.toFixed(1)+" Hz";
		text_bandwidth.innerText = "Bandwidth: "+formatBytes(mean_bytes * rate)+"/s";
	}
}

const throttle = document.getElementById('{uniqueID}_throttle');

function throttleMs(){
	return Math.max(0, parseInt(throttle.value) || 0);
}

function applyThrottle(){
	clearTimeout(throttle_timer);

	if(throttleMs() == active_throttle)
		return;

	saveSettings();
	connect();
}

throttle.addEventListener("input", (event) =>{
	clearTimeout(throttle_timer);
	throttle_timer = setTimeout(applyThrottle, 1000);
});

throttle.addEventListener("change", (event) =>{
	throttle.value = throttleMs();
	applyThrottle();
});

rotationbox.addEventListener("change", (event) => {
	saveSettings();
});

//Settings

if(settings.hasOwnProperty("{uniqueID}")){
	const loaded_data  = settings["{uniqueID}"];
	topic = loaded_data.topic;
	mode = loaded_data.mode ?? "mjpeg";


	throttle.value = loaded_data.throttle;

	opacitySlider.value = loaded_data.opacity;
	opacityValue.innerText = loaded_data.opacity;

	widthSlider.value = loaded_data.width;
	widthValue.innerText = loaded_data.width;
	rotationbox.value = loaded_data.rotation;

	last_natural_width = loaded_data.last_natural_width ?? 400;
	last_natural_height = loaded_data.last_natural_height ?? 300;

	if(loaded_data.img_pos_x !== undefined){
		img_pos_x = loaded_data.img_pos_x;
		img_pos_y = loaded_data.img_pos_y;
	}else if(loaded_data.img_offset_x !== undefined){
		const size = imageSize();
		img_pos_x = toFraction(parseFloat(loaded_data.img_offset_x), size.visual_width, window.innerWidth);
		img_pos_y = toFraction(parseFloat(loaded_data.img_offset_y), size.visual_height, window.innerHeight);
	}

	[canvas, video].forEach(element => {
		element.style.opacity = loaded_data.opacity;
		element.style.transform = `translate(-50%, -50%) rotate(${loaded_data.rotation}deg)`;
	});

	displayImage();
}else{
	saveSettings();
}

function saveSettings(){
	settings["{uniqueID}"] = {
		topic: topic,
		mode: mode,
		opacity: opacitySlider.value,
		throttle: throttle.value,
		width: widthSlider.value,
		img_pos_x: img_pos_x,
		img_pos_y: img_pos_y,
		rotation: rotationbox.value,
		last_natural_width: last_natural_width,
		last_natural_height: last_natural_height
	}
	settings.save();

	[canvas, video].forEach(element => {
		element.style.opacity = opacitySlider.value;
		element.style.transform = `translate(-50%, -50%) rotate(${rotationbox.value}deg)`;
	});
	displayImage();
}

const PNG_SIGNATURE = [0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A];

function getImageBytes(msg){
	if(typeof msg.data === "string")
		return Uint8Array.fromBase64(msg.data);

	return msg.data instanceof Uint8Array ? msg.data : new Uint8Array(msg.data);
}

function findPngStart(bytes){
	const limit = Math.min(64, bytes.length - PNG_SIGNATURE.length);
	for(let i = 0; i <= limit; i++){
		if(PNG_SIGNATURE.every((value, j) => bytes[i + j] == value))
			return i;
	}

	return 0;
}

//Topic

let blob_url = undefined;

function setCanvasSrc(src){
	if(blob_url !== undefined)
		URL.revokeObjectURL(blob_url);

	blob_url = src.startsWith("blob:") ? src : undefined;
	canvas.src = src;
}

async function getImage(src) {
    return new Promise((resolve, reject) => {
        let img = new Image();
        img.onload = () => resolve(src);
        img.onerror = () => reject(src);
        img.src = src;
    });
}

function callService(service, request){
	return new Promise((resolve, reject) => {
		service.callService(new ROSLIB.ServiceRequest(request), resolve, reject);
	});
}

function showVideo(visible){
	video.style.display = visible ? "" : "none";
	canvas.style.display = visible ? "none" : "";
}

function freezeVideo(){
	if(!has_frame || video.style.display == "none" || video.videoWidth == 0)
		return;

	const snapshot = document.createElement("canvas");
	snapshot.width = video.videoWidth;
	snapshot.height = video.videoHeight;
	snapshot.getContext("2d").drawImage(video, 0, 0);

	canvas.onload = null;
	setCanvasSrc(snapshot.toDataURL("image/jpeg", 0.95));
	showVideo(false);
}

function showStockImage(name){
	if(has_frame){
		freezeVideo();
		return;
	}

	showVideo(false);
	canvas.onload = null;
	setCanvasSrc(stock_images[name]);
	displayImage();
}

function activeMode(){
	return mode == "webrtc" && webrtc_available ? "webrtc" : "mjpeg";
}

function frameTimeout(){
	return Math.max(2000, 2 * throttleMs());
}

function markProgress(){
	last_progress = performance.now();

	if(stale){
		stale = false;
		status.setOK();
	}
}

function updatePipeline(){
	const stream = streams.find(s => s.topic == topic && s.mode == activeMode());
	text_pipeline.innerText = "Pipeline: "+(stream === undefined ? "?" : PIPELINE_DESCRIPTIONS[stream.pipeline] ?? stream.pipeline);
}

function fail(message){
	stream_failed = true;
	status.setError(message);
}

function streamRunning(){
	return !stream_failed && active_stream == activeMode()+":"+topic && performance.now() - last_progress <= frameTimeout();
}

function disconnect(){
	freezeVideo();
	connection_id++;
	active_stream = undefined;

	if(image_topic !== undefined){
		image_topic.unsubscribe(listener);
		image_topic = undefined;
	}

	if(peer !== undefined){
		peer.close();
		peer = undefined;
	}

	if(stats_timer !== undefined){
		clearInterval(stats_timer);
		stats_timer = undefined;
	}

	last_stats = undefined;
	video.srcObject = null;
}

function connect(){
	disconnect();
	active_stream = activeMode()+":"+topic;
	active_throttle = throttleMs();
	stream_failed = false;
	stream_received = false;
	managed_stream = false;
	stale = false;
	last_progress = performance.now();
	last_attempt = last_progress;
	resetLiveData();
	updatePipeline();
	showStockImage("loading");
	saveSettings();

	if(topic == ""){
		fail("Empty topic.");
		return;
	}

	status.setWarn("Starting stream...");

	if(activeMode() == "webrtc")
		connectWebrtc(connection_id);
	else
		connectMjpeg(connection_id);
}

async function connectMjpeg(id){
	let stream_topic = topic;

	try{
		const result = await callService(start_service, {topic: topic, mode: "mjpeg", throttle: throttleMs(), sdp: ""});

		if(!result.success){
			if(id == connection_id)
				fail(result.message);
			return;
		}

		stream_topic = result.stream_topic;
	}catch(error){
		console.warn("Image stream service unavailable, subscribing directly:", error);
	}

	if(id != connection_id)
		return;

	managed_stream = stream_topic != topic;
	status.setWarn("No data received.");

	image_topic = new ROSLIB.Topic({
		ros : rosbridge.ros,
		name : stream_topic,
		messageType : 'sensor_msgs/msg/CompressedImage',
		throttle_rate: throttleMs(),
		queue_length: 1,
		compression: "cbor"
	});
	
	listener = image_topic.subscribe(async (msg) => {  
		markProgress();

		const mime = msg.format.includes("png") ? "image/png" : "image/jpeg";
		let bytes = getImageBytes(msg);

		updateLiveData(msg, typeof msg.data === "string" ? msg.data.length : bytes.byteLength);

		if(mime == "image/png")
			bytes = bytes.subarray(findPngStart(bytes));

		const src = URL.createObjectURL(new Blob([bytes], {type: mime}));

		getImage(src)
			.then((img) => {
			    canvas.onload = () => {
			        last_natural_width = canvas.naturalWidth;
			        last_natural_height = canvas.naturalHeight;
			        text_resolution.innerText = "Resolution: "+canvas.naturalWidth+" x "+canvas.naturalHeight;
			        if(!stream_received){

						//lightweight hackery to show depth in a more usable way, we'd need to re-render it to 8bit to do it properly
						if (msg.format && msg.format.includes("compressedDepth")) {
							canvas.style.filter = "brightness(600%)";
						} else {
							canvas.style.filter = "none";
						}

			            displayImage();
			            status.setOK();
			            stream_received = true;
			            has_frame = true;
			        }
			    };
			    setCanvasSrc(src);
			})
			.catch((e) => {
				URL.revokeObjectURL(src);
				showStockImage("error");
				fail("Failed to decode image.");
			});
	});
}

function waitForIceGathering(pc){
	return new Promise((resolve) => {
		if(pc.iceGatheringState == "complete"){
			resolve();
			return;
		}

		const timeout = setTimeout(resolve, 2000);
		pc.addEventListener("icegatheringstatechange", () => {
			if(pc.iceGatheringState == "complete"){
				clearTimeout(timeout);
				resolve();
			}
		});
	});
}

async function connectWebrtc(id){
	const pc = new RTCPeerConnection();
	peer = pc;
	managed_stream = true;

	pc.addTransceiver("video", {direction: "recvonly"});

	pc.addEventListener("track", (event) => {
		video.srcObject = new MediaStream([event.track]);
	});

	pc.addEventListener("connectionstatechange", () => {
		if(id != connection_id)
			return;

		if(pc.connectionState == "failed"){
			showStockImage("error");
			fail("WebRTC connection failed, the robot may not be reachable over UDP.");
		}else if(pc.connectionState == "disconnected"){
			stale = true;
			status.setWarn("WebRTC connection interrupted.");
		}
	});

	try{
		await pc.setLocalDescription(await pc.createOffer());
		await waitForIceGathering(pc);

		if(id != connection_id)
			return;

		const result = await callService(start_service, {topic: topic, mode: "webrtc", throttle: throttleMs(), sdp: pc.localDescription.sdp});

		if(id != connection_id)
			return;

		if(!result.success){
			showStockImage("error");
			fail(result.message);
			return;
		}

		await pc.setRemoteDescription({type: "answer", sdp: result.sdp});
	}catch(error){
		if(id != connection_id)
			return;

		showStockImage("error");
		fail("Failed to start WebRTC stream: "+error);
		return;
	}

	if(id != connection_id)
		return;

	text_compression.innerText = "Compression: H264";
	text_type.innerText = "Type: Video";
	status.setWarn("Waiting for video...");
	stats_timer = setInterval(() => updateWebrtcStats(pc).catch(() => {}), 1000);
}

async function updateWebrtcStats(pc){
	const stats = await pc.getStats();

	stats.forEach(report => {
		if(report.type != "inbound-rtp" || report.kind != "video")
			return;

		if(last_stats !== undefined){
			const seconds = (report.timestamp - last_stats.timestamp) / 1000;
			const frames = report.framesDecoded - last_stats.framesDecoded;
			const bytes = report.bytesReceived - last_stats.bytesReceived;

			text_rate.innerText = "Rate: "+(frames / seconds).toFixed(1)+" Hz";
			text_bandwidth.innerText = "Bandwidth: "+formatBytes(bytes / seconds)+"/s";
			text_datasize.innerText = "Data size: "+(frames > 0 ? formatBytes(bytes / frames)+" per frame" : "?");

			if(frames > 0)
				markProgress();
		}

		last_stats = report;
	});
}

video.addEventListener("resize", () => {
	if(video.videoWidth == 0)
		return;

	last_natural_width = video.videoWidth;
	last_natural_height = video.videoHeight;
	text_resolution.innerText = "Resolution: "+video.videoWidth+" x "+video.videoHeight;

	showVideo(true);
	displayImage();
	status.setOK();
	stream_received = true;
	has_frame = true;
	markProgress();
	saveSettings();
});

async function getStreams(){
	try{
		const result = await callService(list_service, {});
		return result.topics.map((stream_topic, i) => ({topic: stream_topic, type: result.types[i], mode: result.modes[i], pipeline: result.pipelines[i]}));
	}catch(error){
		const topics = await rosbridge.get_topics("sensor_msgs/msg/CompressedImage");
		return topics.filter(t => !t.startsWith("/vizanti/")).map(t => ({topic: t, type: "sensor_msgs/msg/CompressedImage", mode: "mjpeg", pipeline: "passthrough"}));
	}
}

function optionHTML(stream_topic, stream_type){
	return "<option value='"+stream_topic+"'>"+stream_topic+(stream_type == "" ? "" : " ("+stream_type.split("/").pop()+")")+"</option>";
}

async function loadTopics(){
	streams = await getStreams();
	webrtc_available = streams.some(s => s.mode == "webrtc");

	if(mode === undefined){
		mode = webrtc_available ? "webrtc" : "mjpeg";
		throttle.value = webrtc_available ? 200 : 500;
	}

	webrtcbox.checked = activeMode() == "webrtc";
	webrtcbox.disabled = !webrtc_available;
	webrtc_note.style.display = webrtc_available ? "none" : "";

	const topics = streams.filter(s => s.mode == "mjpeg");

	let topiclist = "";
	topics.forEach(stream => {
		topiclist += optionHTML(stream.topic, stream.type);
	});

	if(topic == "" && topics.length > 0){
		topic = topics[0].topic;
	}else if(topic != "" && !topics.some(s => s.topic == topic)){
		topiclist += optionHTML(topic, "");
	}

	selectionbox.innerHTML = topiclist;
	selectionbox.value = topic;

	if(!streamRunning())
		connect();
}

selectionbox.addEventListener("change", (event) => {
	topic = selectionbox.value;
	has_frame = false;
	connect();
});

webrtcbox.addEventListener("change", (event) => {
	mode = webrtcbox.checked ? "webrtc" : "mjpeg";
	connect();
});

const watchdog_timer = setInterval(() => {
	if(topic == "" || !rosbridge.connected || !(stream_failed || managed_stream))
		return;

	const now = performance.now();
	const silent = now - last_progress;

	if(!stream_failed && silent <= frameTimeout())
		return;

	const retry_in = RETRY_INTERVAL - (now - last_attempt);

	if(retry_in <= 0){
		connect();
		return;
	}

	if(!stream_failed){
		stale = true;
		status.setWarn("No data for "+Math.floor(silent / 1000)+" s, retrying in "+Math.ceil(retry_in / 1000)+" s.");
	}
}, 1000);

icon.addEventListener("click", ()=> {
	loadTopics();
});

loadTopics();

//preview for definining position
let preview_active = false;

function onStart(event) {
	preview_active = true;
	document.addEventListener('mousemove', onMove);
	document.addEventListener('touchmove', onMove);
	document.addEventListener('mouseup', onEnd);
	document.addEventListener('touchend', onEnd);
}

function imageSize(){
	const rotation = ((parseFloat(rotationbox.value) % 360) + 360) % 360;
	const isSideways = (rotation === 90 || rotation === 270);

	let img_width, img_height;
	if(isSideways) {
	    img_height = parseFloat(widthSlider.value);
	    img_width = (img_height * last_natural_width) / (vwToVh(last_natural_height));
	} else {
	    img_width = parseFloat(widthSlider.value);
	    img_height = (vwToVh(img_width) * last_natural_height) / last_natural_width;
	}

	const visual_width = isSideways ? img_height * window.innerHeight / window.innerWidth : img_width;
	const visual_height = isSideways ? img_width * window.innerWidth / window.innerHeight : img_height;

	return {img_width, img_height, visual_width, visual_height};
}

function toFraction(center, extent, length){
	const free = 100 - extent;

	if(free <= 0)
		return 0.5;

	const fraction = clamp((center - extent / 2) / free, 0, 1);
	const snap = SNAP_MARGIN / length * 100;

	if(fraction * free < snap)
		return 0;

	if((1 - fraction) * free < snap)
		return 1;

	return fraction;
}

function displayImage(){

	if(canvas.naturalWidth == 0)
		return;

	const size = imageSize();
	const offset_x = size.visual_width / 2 + img_pos_x * (100 - size.visual_width);
	const offset_y = size.visual_height / 2 + img_pos_y * (100 - size.visual_height);

	imgpreview.style.left = offset_x + "vw";
	imgpreview.style.top  = offset_y + "vh";

	[canvas, video].forEach(element => {
		element.style.width  = size.img_width  + "vw";
		element.style.height = size.img_height + "vh";
		element.style.left = offset_x + "vw";
		element.style.top  = offset_y + "vh";
	});
}

function onResize(){
	displayImage();
}

window.addEventListener('resize', onResize);

function onMove(event) {
	if (preview_active) {
		event.preventDefault();
		let currentX, currentY;
		if (event.type === "touchmove") {
			currentX = event.touches[0].clientX;
			currentY = event.touches[0].clientY;
		} else {
			currentX = event.clientX;
			currentY = event.clientY;
		}
		const size = imageSize();
		img_pos_x = toFraction(currentX / window.innerWidth * 100, size.visual_width, window.innerWidth);
		img_pos_y = toFraction(currentY / window.innerHeight * 100, size.visual_height, window.innerHeight);
		saveSettings();
	}
}

function onEnd() {
	preview_active = false;
	document.removeEventListener('mousemove', onMove);
	document.removeEventListener('touchmove', onMove);
	document.removeEventListener('mouseup', onEnd);
	document.removeEventListener('touchend', onEnd);
}
  
imgpreview.addEventListener('mousedown', onStart);
imgpreview.addEventListener('touchstart', onStart);

displayImage();

window.addEventListener("{uniqueID}_destroy", () => {
	clearTimeout(throttle_timer);
	clearInterval(watchdog_timer);
	disconnect();

	if(blob_url !== undefined)
		URL.revokeObjectURL(blob_url);

	window.removeEventListener("resize", onResize);
	document.removeEventListener("mousemove", onMove);
	document.removeEventListener("touchmove", onMove);
	document.removeEventListener("mouseup", onEnd);
	document.removeEventListener("touchend", onEnd);
}, {once: true});

console.log("Image Widget Loaded {uniqueID}")