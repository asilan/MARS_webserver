// Integrated Robot Navigation & Path Planning JavaScript

// Wait for DOM to be fully loaded
document.addEventListener('DOMContentLoaded', function() {
    // Initialize DOM element references
    initializeElements();
    
    // Initialize button states
    if (pauseResumeNavigationRef) pauseResumeNavigationRef.disabled = true;
    if (startStopNavigationRef) startStopNavigationRef.disabled = true;
    
    // Initialize touch device detection
    isTouchDevice = 'ontouchstart' in window || navigator.maxTouchPoints > 0;
    
    // Initialize collapsible sections
    initializeCollapsibleSections();
});

// ==================== GLOBAL VARIABLES ====================

// Robot Navigation Variables
var iGoal = 0;
var ros = null;
var moveBaseClient = null;
var robotMarker = null;
var map, infoWindow, markers = [];
var markerLabel = 1;
var odometryListener = null;
var gpsListener = null;
var robotOrientation = 0;
var goal = null;
var goals = [];
var goalSelected = [];
var goalPath;

// Path Planning Variables
var fieldBorder;
var navigationPath;
var ABLine;
var borderVertices = [];
var ABLineMarkers = [];
var navigationPathMarkers = [];
var overlay;
var currentWaypointIndex = -1;
var waypoints = [];

// Touch gesture variables
var touchStartX = 0;
var touchStartY = 0;
var touchStartTime = 0;
var isTouchDevice = false;
var lastTouchTime = 0;
var touchTimeout = null;

// DOM element references
let tableRef;
let startStopNavigationRef;
let addWaypointRef;
let pauseResumeNavigationRef;
let statusIndicator;
let connectionText;
let goalCount;
let currentGoal;

// ==================== COLLAPSIBLE SECTIONS ====================

// Section states - track which sections are collapsed
var sectionStates = {
    connection: false,
    goals: false,
    navigation: false,
    drawing: false,
    parameters: false,
    path: false,
};

// Path planning panel state
var pathPlanningPanelVisible = true;

function initializeCollapsibleSections() {
    // Load saved states from localStorage
    const savedStates = localStorage.getItem('sectionStates');
    if (savedStates) {
        sectionStates = { ...sectionStates, ...JSON.parse(savedStates) };
    }
    
    // Load path planning panel state
    const savedPanelState = localStorage.getItem('pathPlanningPanelVisible');
    if (savedPanelState !== null) {
        pathPlanningPanelVisible = JSON.parse(savedPanelState);
    }
    
    // Apply saved states
    Object.keys(sectionStates).forEach(sectionId => {
        if (sectionStates[sectionId]) {
            const section = document.querySelector(`[data-section="${sectionId}"]`);
            if (section) {
                section.classList.add('collapsed');
            }
        }
    });
    
    // Apply path planning panel state
    if (!pathPlanningPanelVisible) {
        togglePathPlanningPanel();
    }
}

function toggleSection(sectionId) {
    const section = document.querySelector(`[data-section="${sectionId}"]`);
    if (!section) return;
    
    const isCollapsed = section.classList.contains('collapsed');
    
    if (isCollapsed) {
        // Expand section
        section.classList.remove('collapsed');
        sectionStates[sectionId] = false;
    } else {
        // Collapse section
        section.classList.add('collapsed');
        sectionStates[sectionId] = true;
    }
    
    // Save state to localStorage
    localStorage.setItem('sectionStates', JSON.stringify(sectionStates));
    
    // Add haptic feedback on touch devices
    if (isTouchDevice && navigator.vibrate) {
        navigator.vibrate(25);
    }
}

function getSectionTitle(sectionId) {
    const titles = {
        connection: 'Connection Settings',
        goals: 'Navigation Goals',
        navigation: 'Navigation Control',
        drawing: 'Drawing Settings',
        parameters: 'Path Parameters',
        path: 'Path Operations',
    };
    return titles[sectionId] || sectionId;
}

function expandAllSections() {
    Object.keys(sectionStates).forEach(sectionId => {
        const section = document.querySelector(`[data-section="${sectionId}"]`);
        if (section && section.classList.contains('collapsed')) {
            section.classList.remove('collapsed');
            sectionStates[sectionId] = false;
        }
    });
    localStorage.setItem('sectionStates', JSON.stringify(sectionStates));
}

function collapseAllSections() {
    Object.keys(sectionStates).forEach(sectionId => {
        const section = document.querySelector(`[data-section="${sectionId}"]`);
        if (section && !section.classList.contains('collapsed')) {
            section.classList.add('collapsed');
            sectionStates[sectionId] = true;
        }
    });
    localStorage.setItem('sectionStates', JSON.stringify(sectionStates));
}

function togglePathPlanningPanel() {
    const appContainer = document.querySelector('.app-container');
    const toggleIcon = document.getElementById('pathPlanningToggleIcon');
    
    if (pathPlanningPanelVisible) {
        // Hide path planning panel
        appContainer.classList.add('path-planning-hidden');
        toggleIcon.className = 'fas fa-eye-slash';
        pathPlanningPanelVisible = false;
    } else {
        // Show path planning panel
        appContainer.classList.remove('path-planning-hidden');
        toggleIcon.className = 'fas fa-route';
        pathPlanningPanelVisible = true;
    }
    
    // Save state to localStorage
    localStorage.setItem('pathPlanningPanelVisible', JSON.stringify(pathPlanningPanelVisible));
    
    // Add haptic feedback on touch devices
    if (isTouchDevice && navigator.vibrate) {
        navigator.vibrate(25);
    }
}

// ==================== INITIALIZATION ====================

function initializeElements() {
    tableRef = document.getElementById("goal_table");
    startStopNavigationRef = document.getElementById("startStopNavigation");
    pauseResumeNavigationRef = document.getElementById("pauseResumeNavigation");
    addWaypointRef = document.getElementById("addWaypoint");
    statusIndicator = document.getElementById("statusIndicator");
    connectionText = document.getElementById("connectionText");
    goalCount = document.getElementById("goalCount");
    currentGoal = document.getElementById("currentGoal");
    
    // Initialize button states
    if (pauseResumeNavigationRef) pauseResumeNavigationRef.disabled = true;
    if (startStopNavigationRef) startStopNavigationRef.disabled = true;
    if (addWaypointRef) addWaypointRef.disabled = true;
}

// ==================== MAP INITIALIZATION ====================

async function initMap() {
    const { Map } = await google.maps.importLibrary("maps");
    map = new Map(document.getElementById("map"), {
        center: { lat: 0, lng: 0 },
        zoom: 10,
        mapId: 'a3e4f29e80a2d576',
        mapTypeControl: true,
        mapTypeControlOptions: {
            style: google.maps.MapTypeControlStyle.HORIZONTAL_BAR,
            position: google.maps.ControlPosition.TOP_LEFT,
        },
        zoomControl: false, // We'll use custom zoom controls
        scaleControl: true,
        streetViewControl: false,
        fullscreenControl: true,
        clickableIcons: false,
        gestureHandling: 'greedy', // Better touch handling
        styles: [
            {
                featureType: "poi",
                elementType: "labels",
                stylers: [{ visibility: "off" }]
            }
        ]
    });
    
    infoWindow = new google.maps.InfoWindow();

    // Try to get user's location
    if (navigator.geolocation) {
        navigator.geolocation.getCurrentPosition(
            (position) => {
                const pos = {
                    lat: position.coords.latitude,
                    lng: position.coords.longitude,
                };
                map.setCenter(pos);
                map.setZoom(18);
            },
            () => {
                handleLocationError(true, infoWindow, map.getCenter());
            }
        );
    }
    
    // Add click listener for adding goals
    google.maps.event.addListener(map, 'click', function (event) {
        addMarker(event.latLng);
        updateStats();
    });
}

function handleLocationError(browserHasGeolocation, infoWindow, pos) {
    infoWindow.setPosition(pos);
    infoWindow.setContent(
        browserHasGeolocation
            ? "Error: The Geolocation service failed."
            : "Error: Your browser doesn't support geolocation."
    );
    infoWindow.open(map);
}

// ==================== MAP CONTROLS ====================

function zoomIn() {
    if (map) {
        map.setZoom(map.getZoom() + 1);
    }
}

function zoomOut() {
    if (map) {
        map.setZoom(map.getZoom() - 1);
    }
}

function centerOnRobot() {
    if (robotMarker && map) {
        map.setCenter(robotMarker.position);
        map.setZoom(18);
        
        // Add haptic feedback on touch devices
        if (isTouchDevice && navigator.vibrate) {
            navigator.vibrate(25);
        }
    }
}

// ==================== PATH PLANNING FUNCTIONS ====================

function drawBorderCheck() {
    if (document.getElementById('drawBorderCheckbox').checked) {
        document.getElementById('drawFirstRowCheckbox').checked = false;
        google.maps.event.clearListeners(map, 'click');
        google.maps.event.addListener(map, 'click', function (event) {
            drawBorder(event.latLng);
        });
        if (fieldBorder) {
            fieldBorder.setEditable(true);
            fieldBorder.setDraggable(true);
        }
    } else {
        google.maps.event.clearListeners(map, 'click');
        if (fieldBorder) {
            fieldBorder.setEditable(false);
            fieldBorder.setDraggable(false);
        }
    }
}

function drawFirstRowCheck() {
    if (document.getElementById('drawFirstRowCheckbox').checked) {
        document.getElementById('drawBorderCheckbox').checked = false;
        google.maps.event.clearListeners(map, 'click');
        if (fieldBorder) {
            fieldBorder.setEditable(false);
            fieldBorder.setDraggable(false);
        }
        google.maps.event.addListener(map, 'click', function (event) {
            drawFirstRow(event.latLng);
        });
        ABLineMarkers.forEach(function (marker) {
            marker.gmpDraggable = true;
        });
    } else {
        google.maps.event.clearListeners(map, 'click');
        google.maps.event.addListener(map, 'click', function (event) {
            addMarker(event.latLng);
            updateStats();
        });
        
        ABLineMarkers.forEach(function (marker) {
            marker.gmpDraggable = false;
        });
    }
}

function drawBorder(latLng) {
    if (document.getElementById('drawBorderCheckbox').checked) {
        if (!fieldBorder) {
            fieldBorder = new google.maps.Polygon({
                paths: [latLng],
                strokeColor: '#228B22',
                strokeOpacity: 1.0,
                strokeWeight: 3,
                fillColor: "#FF0000",
                fillOpacity: 0.35,
            });
            fieldBorder.setMap(map);
            fieldBorder.setEditable(true);
            fieldBorder.setDraggable(true);
        } else {
            var path = fieldBorder.getPath();
            path.insertAt(path.length, latLng);
        }
    }
}

function drawFirstRow(latLng) {
    if (ABLineMarkers.length > 1) {
        return;
    }
    var marker = new google.maps.marker.AdvancedMarkerElement({
        map,
        position: latLng,
        zIndex: ABLineMarkers.length,
        content: createMarkerContent(ABLineMarkers.length == 0 ? 'A' : 'B', '#EDA511', 35),
        gmpClickable: true,
        gmpDraggable: true,
    });

    let infoWindow = null;
    marker.addListener('dragend', function () {
        updateABLine(this.zIndex, this.position.lat, this.position.lng);
        if (infoWindow) {
            if (infoWindow.open) {
                updateInfoWindowValues(this.zIndex, this.position.lat, this.position.lng);
            }
        }
    });

    marker.addListener('drag', function () {
        updateABLine(this.zIndex, this.position.lat, this.position.lng);
        if (infoWindow) {
            if (infoWindow.open) {
                updateInfoWindowValues(this.zIndex, this.position.lat, this.position.lng);
            }
        }
    });

    marker.addListener('gmp-click', function () {
        let popupContent = getWaypointPopup(ABLineMarkers[this.zIndex], this.zIndex, true);
        const headerContent = document.createElement('div');
        headerContent.innerHTML = `<b>` + (this.zIndex == 0 ? `Point A` : `Point B`) + `</b>`;

        if (infoWindow) {
            if (infoWindow.isOpen) {
                infoWindow.close();
            }
        }

        infoWindow = new google.maps.InfoWindow({
            content: popupContent,
            maxWidth: 300,
            headerContent: headerContent,
        });

        infoWindow.open({
            anchor: this,
            map,
            shouldFocus: true
        });
    });

    ABLineMarkers.push(marker);

    if (!ABLine) {
        ABLine = new google.maps.Polyline({
            path: [latLng],
            geodesic: true,
            strokeColor: '#EDA511',
            strokeOpacity: 1.0,
            strokeWeight: 3,
        });
        ABLine.setMap(map);
    } else {
        let path = ABLine.getPath();
        if (path.getLength() < 2) {
            path.insertAt(1, latLng);
        }
    }
}

function createMarkerContent(label, color, size = 40) {
    const content = document.createElement("div");
    content.innerHTML = `
        <div style="
            width: ${size}px;
            height: ${size}px;
            background-color: ${color};
            border-radius: 50%;
            border: 2px solidrgb(194, 194, 194);
            display: flex;
            align-items: center;
            justify-content: center;
            color: white;
            font-weight: bold;
            font-size: ${size / 2}px;
            box-shadow: 0 2px 4px rgba(0,0,0,0.2);
            transform: translate(0%, 50%);
            position: relative;
        ">
            ${label}
        </div>
    `;
    return content;
}

// ==================== PATH GENERATION ====================


function clearGoals() {
    if (goals.length==0) return;
    const confirmed = confirm("Are you sure you want to delete all waypoints?");
    if (confirmed) {
        clear();
    }
    
}

function clear() {
    if (goals.length > 0) {
        if (goalPath) {
        markers.forEach(function (marker) {
            marker.setMap(null);
        });
        goalPath.setMap(null);
        goalPath = null;
        }
        goals = [];
        markers = []
        goalSelected = [];
        markerLabel = 1;
    }
}

function latLonToZoneNumber(longitude, latitude) {
    if (56 <= latitude && latitude < 64 && 3 <= longitude && longitude < 12) return 32;
  
    if (72 <= latitude && latitude <= 84 && longitude >= 0) {
      if (longitude <  9) return 31;
      if (longitude < 21) return 33;
      if (longitude < 33) return 35;
      if (longitude < 42) return 37;
    }
  
    return Math.floor((longitude + 180) / 6) + 1;
}

function latLonToProj(longitude, latitude)
{
    zone_number = latLonToZoneNumber(longitude, latitude);
    if (latitude > 0)
        return `EPSG:${32600+zone_number}`;
    else
        return `EPSG:${32700+zone_number}`;
    
}

function generatePath() {


    if (fieldBorder && fieldBorder.getPath().getLength() > 2 && ABLine && ABLine.getPath().getLength() == 2) {

        const confirmed = confirm("This will delete current waypoints. Do you want to continue?");
        if (!confirmed) {
            return;
        }
    
        clear();


        var ABLineUTM = [];
        path = ABLine.getPath();
        vertices = path.getArray();
        
        // Define projections using proj4
        var wgs84 = proj4.defs('EPSG:4326'); //  Web Mercator (Google Maps projection)
        var utm = proj4.defs(latLonToProj(vertices[0].lng(), vertices[0].lat())); // UTM


        // Convert AB line start point
        let point = proj4(wgs84, utm, [vertices[0].lng(), vertices[0].lat()]);
        var utm_x1 = point[0];
        var utm_y1 = point[1];
        ABLineUTM.push([utm_x1, utm_y1]);
        
        // Convert AB line end point
        point = proj4(wgs84, utm, [vertices[1].lng(), vertices[1].lat()]);
        var utm_x2 = point[0];
        var utm_y2 = point[1];
        ABLineUTM.push([utm_x2, utm_y2]);
        

        var path = fieldBorder.getPath();
        var vertices = path.getArray();
        var bordPolygonUTM = [];

        for (let i = 0; i < vertices.length; i++) {
            // Convert lat/lng to meters using proj4
            let point = proj4(wgs84, utm, [vertices[i].lng(), vertices[i].lat()]);
            var utm_x = point[0]; // Easting
            var utm_y = point[1]; // Northing
            bordPolygonUTM.push([utm_x, utm_y]);
        }
        
        

        let theta = Math.atan2(ABLineUTM[1][1] - ABLineUTM[0][1], ABLineUTM[1][0] - ABLineUTM[0][0]);
        let A = angle2matrix(theta);

        let bordPolygonUTMTransformed = coord_reverse_transform(bordPolygonUTM, A, ABLineUTM[0]);
        let ABLineUTMTransformed = coord_reverse_transform(ABLineUTM, A, ABLineUTM[0]);

        let numRows = Number(document.getElementById("rowNum").value);
        let rowDistance = Number(document.getElementById("rowDist").value);
        let eastingOffset = Number(document.getElementById("eastingOffset").value);
        let northingOffset = Number(document.getElementById("northingOffset").value);

        let horizontal_lines = generate_lineset(ABLineUTMTransformed, numRows, rowDistance);
        var direction = true;
        path = [];
        
        for (var i = 0; i < horizontal_lines.length; i++) {
            let hl = horizontal_lines[i];
            let y0 = hl[0][1];
            let y1 = hl[0][1] + rowDistance;
            let [intersections, xmin, xmax] = polygon_intersection(hl, bordPolygonUTMTransformed);
            var vertice_keep;
            
            if (intersections.length > 0) {
                if (rowDistance > 0) {
                    vertice_keep = bordPolygonUTMTransformed.filter(value => value[1] < y0 && value[1] > y1 && value[0] > xmin && value[0] < xmax);
                } else {
                    vertice_keep = bordPolygonUTMTransformed.filter(value => value[1] > y0 && value[1] < y1 && value[0] > xmin && value[0] < xmax);
                }
                
                if (vertice_keep.length > 0) {
                    intersections = intersections.concat(vertice_keep);
                }
                
                if (direction)
                    intersections.sort((a, b) => a[0] - b[0]);
                else
                    intersections.sort((a, b) => b[0] - a[0]);
                    
                path = path.concat(intersections);
                direction = !direction;
            }
        }

        let path_global = coord_transform(path, A, ABLineUTM[0]);
        
        // Apply offsets to the path
        for (var i = 0; i < path_global.length; i++) {
            path_global[i][0] += eastingOffset; // Add easting offset
            path_global[i][1] += northingOffset; // Add northing offset
        }
        
        // Convert back to lat/lng using proj4
        var path_global_latlng = [];
        for (var i = 0; i < path_global.length; i++) {
            // Convert from meters back to lat/lng using proj4
            let point = proj4(utm, wgs84, [path_global[i][0], path_global[i][1]]);
            var latlng = new google.maps.LatLng(point[1], point[0]); // lat, lng
            addMarker(latlng);
        }
        
        // showPathOnMap(path_global_latlng);
        console.log("isConvex: " + isConvex(bordPolygonUTM));
        showNotification('Path generated successfully!', 'success');
    } else {
        showNotification('Please draw field border and AB line first', 'warning');
    }
}

function showPathOnMap(path_global) {
    if (path_global.length > 0) {
        if (navigationPath) {
            navigationPathMarkers.forEach(function (marker) {
                marker.setMap(null);
            });
            navigationPath.setMap(null);
        }
        
        navigationPath = new google.maps.Polyline({
            path: path_global,
            geodesic: true,
            strokeColor: '#0000FF',
            strokeOpacity: 1.0,
            strokeWeight: 3
        });
        navigationPath.setMap(map);

        for (var i = 0; i < path_global.length; i++) {
            var marker = new google.maps.marker.AdvancedMarkerElement({
                map,
                position: path_global[i],
                zIndex: i,
                content: createMarkerContent(i + 1, '#0000FF'),
                gmpClickable: true,
                gmpDraggable: true,
            });
            navigationPathMarkers.push(marker);
            
            let infoWindow = null;

            marker.addListener('dragend', function () {
                updateWaypoint(this.zIndex, this.position.lat, this.position.lng, document.getElementById("speed").value);
                if (infoWindow) {
                    if (infoWindow.open) {
                        updateInfoWindowValues(this.zIndex, this.position.lat, this.position.lng);
                    }
                }
            });

            marker.addListener('drag', function () {
                updateWaypoint(this.zIndex, this.position.lat, this.position.lng, document.getElementById("speed").value);
                if (infoWindow) {
                    if (infoWindow.open) {
                        updateInfoWindowValues(this.zIndex, this.position.lat, this.position.lng);
                    }
                }
            });

            marker.addListener('gmp-click', function () {
                let popupContent = getWaypointPopup(navigationPathMarkers[this.zIndex], this.zIndex);
                const headerContent = document.createElement('div');
                headerContent.innerHTML = `<b>Waypoint ${this.zIndex + 1}</b>`;
                
                if (infoWindow) {
                    if (infoWindow.isOpen) {
                        infoWindow.close();
                    }
                }

                infoWindow = new google.maps.InfoWindow({
                    content: popupContent,
                    maxWidth: 300,
                    zIndex: 2000,
                    headerContent: headerContent,
                });

                infoWindow.open({
                    anchor: this,
                    map,
                    shouldFocus: true
                });
            });
        }
    }
}

// ==================== UTILITY FUNCTIONS ====================

function generate_lineset(start_line, num_lines, distance) {
    var lines = [];
    for (let i = 0; i < num_lines; i++) {
        let line = [[start_line[0][0], start_line[0][1] + i * distance], [start_line[1][0], start_line[1][1] + i * distance]];
        lines.push(line);
    }
    return lines;
}

function angle2matrix(theta) {
    var A = [
        [Math.cos(theta), -Math.sin(theta)],
        [Math.sin(theta), Math.cos(theta)]
    ];
    return A;
}

function coord_reverse_transform(coords, A, b) {
    var new_coords = [];
    for (var i = 0; i < coords.length; i++) {
        var coord = coords[i];
        var new_coord = [
            A[0][0] * (coord[0] - b[0]) + A[1][0] * (coord[1] - b[1]),
            A[0][1] * (coord[0] - b[0]) + A[1][1] * (coord[1] - b[1])
        ];
        new_coords.push(new_coord);
    }
    return new_coords;
}

function coord_transform(coords, A, b) {
    var new_coords = [];
    for (var i = 0; i < coords.length; i++) {
        var coord = coords[i];
        var new_coord = [
            A[0][0] * coord[0] + A[0][1] * coord[1] + b[0],
            A[1][0] * coord[0] + A[1][1] * coord[1] + b[1]
        ];
        new_coords.push(new_coord);
    }
    return new_coords;
}

function line_intersection(line, segment) {
    var a = line[0];
    var b = line[1];
    var c = segment[0];
    var d = segment[1];
    var denominator = (b[1] - a[1]) * (d[0] - c[0]) - (a[0] - b[0]) * (c[1] - d[1]);
    if (denominator == 0) {
        return null;
    }
    var numerator1 = (a[0] - c[0]) * (d[1] - c[1]) - (a[1] - c[1]) * (d[0] - c[0]);
    var numerator2 = (a[0] - c[0]) * (b[1] - a[1]) - (a[1] - c[1]) * (b[0] - a[0]);
    var r = numerator1 / denominator;
    var s = numerator2 / denominator;
    if (s >= 0 && s <= 1) {
        return [
            a[0] + r * (b[0] - a[0]),
            a[1] + r * (b[1] - a[1])
        ];
    } else {
        return null;
    }
}

function polygon_intersection(line, polygon) {
    var intersections = [];
    var xmax = 0;
    var xmin = 0;
    var xs = [];
    for (var i = 0; i < polygon.length; i++) {
        var segment = [polygon[i], polygon[(i + 1) % polygon.length]];
        var intersect = line_intersection(line, segment);
        if (intersect) {
            xs.push(intersect[0]);
            intersections.push(intersect);
        }
    }

    xmin = Math.min(...xs);
    xmax = Math.max(...xs);

    return [intersections, xmin, xmax];
}

function CrossProduct(A) {
    var X1 = (A[1][0] - A[0][0]);
    var Y1 = (A[1][1] - A[0][1]);
    var X2 = (A[2][0] - A[0][0]);
    var Y2 = (A[2][1] - A[0][1]);
    return (X1 * Y2 - Y1 * X2);
}

function isConvex(points) {
    var N = points.length;
    var prev = 0;
    var curr = 0;

    for (var i = 0; i < N; i++) {
        var temp = [points[i], points[(i + 1) % N], points[(i + 2) % N]];
        curr = CrossProduct(temp);

        if (curr != 0) {
            if (curr * prev < 0) {
                return false;
            } else {
                prev = curr;
            }
        }
    }
    return true;
}

// ==================== IMAGE OPERATIONS ====================

function onFileInputChange(value) {
    const input = document.getElementById('file');
    var ext = input.value.match(/\.([^\.]+)$/)[1];
    switch (ext) {
        case 'tif':
            break;
        case 'tiff':
            break;
        default:
            alert('File type is not allowed');
            input.value = '';
    }
}

async function overlayImage() {
    class USGSOverlay extends google.maps.OverlayView {
        bounds_;
        canvas_;
        div_;
        constructor(bounds, canvas) {
            super();
            this.bounds_ = bounds;
            this.canvas_ = canvas;
            this.canvas_.style.width = "100%";
            this.canvas_.style.height = "100%";
            this.canvas_.style.position = "absolute";
            this.div_ = null;
        }
        
        onAdd() {
            this.div_ = document.createElement("div");
            this.div_.style.borderStyle = "none";
            this.div_.style.borderWidth = "0px";
            this.div_.style.position = "absolute";
            this.div_.appendChild(this.canvas_);
            const panes = this.getPanes();
            panes.overlayLayer.appendChild(this.div_);
        }
        
        draw() {
            const overlayProjection = this.getProjection();
            const sw = overlayProjection.fromLatLngToDivPixel(this.bounds_.getSouthWest());
            const ne = overlayProjection.fromLatLngToDivPixel(this.bounds_.getNorthEast());

            if (this.div_) {
                this.div_.style.left = sw.x + "px";
                this.div_.style.top = ne.y + "px";
                this.div_.style.width = ne.x - sw.x + "px";
                this.div_.style.height = sw.y - ne.y + "px";
            }
        }
        
        onRemove() {
            if (this.div_) {
                this.div_.parentNode.removeChild(this.div_);
                this.div_ = null;
            }
        }
    }

    const input = document.getElementById('file');

    if (input.files.length > 0) {
        
        const tiff = await GeoTIFF.fromBlob(input.files[0]);
        const image = await tiff.getImage();
    
        const geoKeys = image.getGeoKeys();
        if (!geoKeys) {
            showNotification("Image is not a GeoTiff", "error");
            return;
        }
        const projObj = geokeysToProj4.toProj4(geoKeys);
        const projection = proj4(projObj.proj4, 'WGS84');
        const origin = image.getOrigin();

        const [gx1, gy1, gx2, gy2] = image.getBoundingBox();

        const bbox1 = projection.forward({
            x: gx1,
            y: gy1
        });
        const bbox2 = projection.forward({
            x: gx2,
            y: gy2
        });

        const origin_latlng = projection.forward({
            x: origin[0],
            y: origin[1]
        });

        const [red, green, blue] = await image.readRasters();

        var canvas = document.createElement('canvas');
        var context = canvas.getContext('2d');
        canvas.width = image.getWidth();
        canvas.height = image.getHeight();
        var imageData = context.createImageData(image.getWidth(), image.getHeight());
        for (let i = 0; i < imageData.data.length; i += 4) {
            imageData.data[i + 0] = red[i/4]; // R value
            imageData.data[i + 1] = green[i/4]; // G value
            imageData.data[i + 2] = blue[i/4]; // B value
            imageData.data[i + 3] = 128; // A value
        }
        context.putImageData(imageData, 0, 0);

        const bounds = new google.maps.LatLngBounds(
            new google.maps.LatLng(bbox1.y, bbox1.x),
            new google.maps.LatLng(bbox2.y, bbox2.x)
        );
        overlay = new USGSOverlay(bounds, canvas);

        overlay.setMap(map);
        map.setCenter(new google.maps.LatLng(origin_latlng.y, origin_latlng.x));
        map.setZoom(18);
        showNotification('Image overlay applied successfully!', 'success');
    } else {
        showNotification('Please select a file first', "warning");
    }
}

// ==================== MISSION DOWNLOAD ====================

function downloadMission() {
    if (goalPath) {
        var path = goalPath.getPath();
        if (path.getLength() > 0) {
            var mission = "QGC WPL 110\r\n0\t1\t0\t0\t0\t0\t0\t0\t0\t0\t0\t1\r\n";
            for (var i = 0; i < path.getLength(); i++) {
                let latlng = path.getAt(i);
                mission += (i+1)+"\t0\t3\t16\t0\t0\t0\t0\t"+latlng.lat().toFixed(9)+"\t"+latlng.lng().toFixed(9)+"\t0.000000\t1\r\n";
            }
            var blob = new Blob([mission], { type: "text/plain;charset=utf-8" });
            const link = document.createElement('a');
            link.href = URL.createObjectURL(blob);
            link.download = "mission.txt";
            link.dispatchEvent(new MouseEvent('click'));
            URL.revokeObjectURL(link.href);
            showNotification('Mission file downloaded successfully!', 'success');
        }
    } else {
        showNotification('Please generate a path first', 'warning');
    }
}

// ==================== WAYPOINT MANAGEMENT ====================

function getWaypointPopup(waypoint, index, if_abline = false) {
    const popupContent = document.createElement('div');
    popupContent.className = 'waypoint-popup';
    
    if (if_abline) {
        popupContent.innerHTML = `
            <div class="form-group">
                <label>Latitude</label>
                <input type="number" id="lat-${index}" value="${waypoint.position.lat.toFixed(9)}" step="0.000000001">
            </div>
            <div class="form-group">
                <label>Longitude</label>
                <input type="number" id="lng-${index}" value="${waypoint.position.lng.toFixed(9)}" step="0.000000001">
            </div>
            <div class="button-group">
                <button onclick="updateABLine(${index})">
                    <i class="fas fa-check"></i>
                    Update
                </button>
            </div>
        `;
    } else {
        popupContent.innerHTML = `
            <div class="form-group">
                <label>Latitude</label>
                <input type="number" id="lat-${index}" value="${waypoint.position.lat.toFixed(9)}" step="0.000000001">
            </div>
            <div class="form-group">
                <label>Longitude</label>
                <input type="number" id="lng-${index}" value="${waypoint.position.lng.toFixed(9)}" step="0.000000001">
            </div>
            <div class="form-group">
                <label>Velocity</label>
                <input type="number" id="velocity-${index}" value="${waypoint.velocity || 0.5}" step="0.01">
            </div>
            <div class="button-group">
                <button onclick="updateWaypoint(${index})">
                    <i class="fas fa-check"></i>
                    Update
                </button>
            </div>
        `;
    }
    return popupContent;
}

function updateABLine(index, lat = undefined, lng = undefined) {
    if (lat == undefined) {
        const latInput = document.getElementById(`lat-${index}`);
        if (latInput) {
            lat = parseFloat(latInput.value);
        }
    }
    if (lng == undefined) {
        const lngInput = document.getElementById(`lng-${index}`);
        if (lngInput) {
            lng = parseFloat(lngInput.value);
        }
    }

    if (isNaN(lat) || isNaN(lng)) {
        alert('Invalid value');
        return;
    }

    let marker = ABLineMarkers[index];
    marker.position = new google.maps.LatLng(lat, lng);
    let path = ABLine.getPath();
    path.setAt(index, new google.maps.LatLng(lat, lng));
}

function updateWaypoint(index, lat = undefined, lng = undefined, velocity = undefined) {
    if (lat == undefined) {
        const latInput = document.getElementById(`lat-${index}`);
        if (latInput) {
            lat = parseFloat(latInput.value);
        }
    }
    if (lng == undefined) {
        const lngInput = document.getElementById(`lng-${index}`);
        if (lngInput) {
            lng = parseFloat(lngInput.value);
        }
    }
    if (velocity == undefined) {
        const velocityInput = document.getElementById(`velocity-${index}`);
        if (velocityInput) {
            velocity = parseFloat(velocityInput.value);
        }
    }

    if (isNaN(lat) || isNaN(lng) || isNaN(velocity)) {
        alert('Invalid value');
        return;
    }

    let marker = navigationPathMarkers[index];
    marker.position = new google.maps.LatLng(lat, lng);
    let path = navigationPath.getPath();
    path.setAt(index, new google.maps.LatLng(lat, lng));
}

function updateInfoWindowValues(index, lat, lng) {
    const latInput = document.getElementById(`lat-${index}`);
    const lngInput = document.getElementById(`lng-${index}`);
    
    if (latInput && lngInput) {
        latInput.value = lat.toFixed(9);
        lngInput.value = lng.toFixed(9);
    }
}

// ==================== ROBOT NAVIGATION FUNCTIONS ====================

// Custom marker icons - will be initialized after Google Maps loads
var unselectedMarkerIcon;
var selectedMarkerIcon;
var reachedMarkerIcon;
var currentMarkerIcon;

// Initialize marker icons after Google Maps loads
function initializeMarkerIcons() {
    if (typeof google !== 'undefined' && google.maps) {
        unselectedMarkerIcon = createCustomMarker('#dc3545', '#ffffff');
        selectedMarkerIcon = createCustomMarker('#007bff', '#ffffff');
        reachedMarkerIcon = createCustomMarker('#6c757d', '#ffffff');
        currentMarkerIcon = createCustomMarker('#28a745', '#ffffff');
    }
}

// Notification system
function showNotification(message, type = 'info') {
    const notification = document.getElementById('notification');
    if (notification) {
        notification.textContent = message;
        notification.className = `notification ${type}`;
        notification.classList.add('show');
        
        // Add haptic feedback on touch devices
        if (isTouchDevice && navigator.vibrate) {
            navigator.vibrate(100);
        }
        
        setTimeout(() => {
            notification.classList.remove('show');
        }, 3000);
    }
}

// Connection status management
function updateConnectionStatus(connected) {
    if (statusIndicator && connectionText) {
        if (connected) {
            statusIndicator.className = 'status-indicator status-connected';
            connectionText.textContent = 'Connected';
            showNotification('Robot connected successfully!', 'success');
        } else {
            statusIndicator.className = 'status-indicator status-disconnected';
            connectionText.textContent = 'Disconnected';
            showNotification('Robot connection lost', 'error');
        }
    }
}

// Statistics update
function updateStats() {
    if (goalCount && currentGoal) {
        goalCount.textContent = goals.length;
        currentGoal.textContent = iGoal > 0 && iGoal <= goals.length ? iGoal : '-';
    }
}

// Create custom SVG marker icons
function createCustomMarker(fillColor, strokeColor) {
    if (typeof google === 'undefined' || !google.maps) {
        return null;
    }
    
    return {
        path: google.maps.SymbolPath.CIRCLE,
        fillColor: fillColor,
        fillOpacity: 0.9,
        strokeColor: strokeColor,
        strokeWeight: 2,
        scale: 8
    };
}

// Touch-optimized functions
function addGoal() {
    if (!ros) {
        showNotification('Please connect to the robot first', 'error');
        return;
    }
    if (robotMarker) {
        addMarker(
            new google.maps.LatLng({ lat: robotMarker.position.lat, lng: robotMarker.position.lng })
        );
        updateStats();
        
        // Add haptic feedback on touch devices
        if (isTouchDevice && navigator.vibrate) {
            navigator.vibrate(50);
        }
    } else {
        showNotification('Robot location is not received', 'error');
    }
}

// Enhanced touch interactions for markers
function addMarker(latLng) {
    if (typeof google === 'undefined' || !google.maps) {
        showNotification('Google Maps not loaded yet', 'error');
        return;
    }
    var marker = new google.maps.marker.AdvancedMarkerElement({
        map,
        position: latLng,
        zIndex: markerLabel - 1,
        content: createMarkerContent(markerLabel, '#007bff', 30),
        gmpClickable: true,
        gmpDraggable: true,
    });
    
    if (!goalPath) {
        goalPath = new google.maps.Polyline({
            strokeColor: '#007bff',
            strokeOpacity: 0.8,
            strokeWeight: 4
        });
        goalPath.setMap(map);
    }
    var path = goalPath.getPath();
    path.push(latLng);

    goals.push([latLng.lat(), latLng.lng()]);
    goalSelected.push(false);

    // Enhanced touch interactions
    marker.addListener('gmp-click', function () {
        if (goalSelected[this.zIndex]) {
            unhighlight(this.zIndex);
        } else {
            highlight(this.zIndex);
        }
    });

    // marker.addListener('dragend', function () {
    //     markers[this.zIndex] = this;
    //     goals[this.zIndex] = [this.position.lat, this.position.lng];

    //     var path = goalPath.getPath();
    //     path.setAt(this.zIndex, new google.maps.LatLng({ lat: this.position.lat, lng: this.position.lng }));
    // });

    marker.addListener('drag', function () {
        markers[this.zIndex] = this;
        goals[this.zIndex] = [this.position.lat, this.position.lng];

        var path = goalPath.getPath();
        path.setAt(this.zIndex, new google.maps.LatLng({ lat: this.position.lat, lng: this.position.lng }));
    });

    markers.push(marker);
    markerLabel = markerLabel + 1;
}

// Goal management functions
function moveUp() {
    
    if (!goalSelected.some(v => v === true)) {
        showNotification("No goals are selected", "warning");
        return;
    }
    for (i = 1; i <= goals.length - 1; i++) {
        if (goalSelected[i]) {
            if (markers[i - 1] && !goalSelected[i - 1]) {
                var m = markers[i];
                m.zIndex = m.zIndex-1;
                m.content = createMarkerContent(m.zIndex+1, '#dc3545', 30);

                markers[i] = markers[i - 1];
                markers[i].zIndex = markers[i].zIndex+1;
                markers[i].content = createMarkerContent(markers[i].zIndex+1, '#007bff', 30);
                markers[i - 1] = m;
                var g = goals[i];
                var s = goalSelected[i];
                goals[i] = goals[i - 1];
                goals[i - 1] = g;
                goalSelected[i] = goalSelected[i - 1];
                goalSelected[i - 1] = s;

                var path = goalPath.getPath();
                var pn = path.getAt(i)
                var pn2 = path.getAt(i-1)
                path.setAt(i-1, pn)
                path.setAt(i, pn2)
            }
        }
    }
}

function moveDown() {
    if (!goalSelected.some(v => v === true)) {
        showNotification("No goals are selected", "warning");
        return;
    }
    for (i = goals.length - 2; i >= 0; i--) {
        if (goalSelected[i]) {
            if (markers[i + 1] && !goalSelected[i + 1]) {
                var m = markers[i];
                m.zIndex = i + 1;
                m.content = createMarkerContent(i + 2, goalSelected[i]?'#dc3545': '#007bff', 30);

                markers[i] = markers[i + 1];
                markers[i].zIndex = i;
                markers[i].content = createMarkerContent(i + 1, goalSelected[i+1]?'#dc3545': '#007bff', 30);

                markers[i + 1] = m;
                var g = goals[i];
                var s = goalSelected[i];
                goals[i] = goals[i + 1];
                goals[i + 1] = g;
                goalSelected[i] = goalSelected[i + 1];
                goalSelected[i + 1] = s;
                var path = goalPath.getPath();
                var pn = path.getAt(i)
                var pn2 = path.getAt(i+1)
                path.setAt(i+1, pn)
                path.setAt(i, pn2)
            }
        }
    }
}

function addRow(latLng) {
    if (!tableRef) return;
    
    newRow = tableRef.insertRow(-1);
    newRow.bgColor = 'white';
    let idCell = newRow.insertCell(0);
    let idText = document.createTextNode(markerLabel.toString());
    idCell.appendChild(idText);
    let latCell = newRow.insertCell(1);
    let latext = document.createTextNode(latLng.lat().toFixed(9));
    latCell.appendChild(latext);
    let lngCell = newRow.insertCell(2);
    let lngText = document.createTextNode(latLng.lng().toFixed(9));
    lngCell.appendChild(lngText);

    newRow.onclick = function () {
        if (this.bgColor == "white")
            highlight(Number(this.cells[0].textContent) - 1);
        else
            unhighlight(Number(this.cells[0].textContent) - 1)
    };
}

function highlight(id) {
    if (!markers[id]) return;
    goalSelected[id] = true;
    markers[id].content = createMarkerContent(id + 1, '#dc3545', 30);
}

function unhighlight(id) {
    if (!markers[id]) return;
    goalSelected[id] = false;
    markers[id].content = createMarkerContent(id + 1, '#007bff', 30);
}

// Goal management functions
function deleteGoals() {

    if (!goalSelected.some(v => v === true)) {
        showNotification("No goals are selected", "warning");
        return;
    }

    const confirmed = confirm("Are you sure you want to delete the selected waypoints?");
    if (!confirmed) {
        return;
    }


    let deletedCount = 0;

    for (var i = 0; i < markers.length; i++) {
        if (goalSelected[i]) {
            markers[i].setMap(null);
            goalPath.getPath().removeAt(i-deletedCount);
            deletedCount++;
        }
        else {
            markers[i].zIndex = markers[i].zIndex - deletedCount;
            markers[i].content = createMarkerContent(markers[i].zIndex + 1, '#007bff', 30);
        }
    }

    if (deletedCount > 0) {
        markers = markers.filter((_, i) => !goalSelected[i]);
        goals = goals.filter((_, i) => !goalSelected[i]);
        goalSelected = goalSelected.filter(v => !v);
        markerLabel = markers.length+1;
        showNotification(`Deleted ${deletedCount} navigation goals`, 'success');
        updateStats();
    } else {
        showNotification('Please select goals to delete', 'info');
    }
}

// File operations
function loadGoal() {
    var input = document.createElement('input');
    input.type = 'file';

    input.onchange = e => {
        var file = e.target.files[0];
        if (file.name.substring(file.name.lastIndexOf(".") + 1, file.name.length) != "txt") {
            showNotification("Unsupported file type", 'error');
            return;
        }

        var reader = new FileReader();
        reader.readAsText(file, 'UTF-8');

        reader.onload = readerEvent => {
            var content = readerEvent.target.result;
            goals = [];
            clearMarkers();
            var lines = content.split("\n");
            lines = lines.splice(2);
            var goal_lat, goal_lng;
            var lat_sum = 0, lng_sum = 0;
            lines.forEach(element => {
                var g = element.split("\t");
                goal_lat = parseFloat(g[8]);
                goal_lng = parseFloat(g[9]);
                if (!isNaN(goal_lat) && !isNaN(goal_lng)) {
                    addMarker(new google.maps.LatLng({ lat: goal_lat, lng: goal_lng }));
                }
                lat_sum += goal_lat;
                lng_sum += goal_lng;
            });
            if (goals.length > 0) {
                map.setCenter({ 'lat': lat_sum / goals.length, 'lng': lng_sum / goals.length });
                showNotification(`Successfully loaded ${goals.length} navigation goals`, 'success');
            } else {
                showNotification('No valid navigation goals found in file', 'warning');
            }
            updateStats();
        }
    }
    input.click();
}

function saveGoal() {
    if (goals.length === 0) {
        showNotification('No navigation goals to save', 'warning');
        return;
    }
    
    var goal_data = '';
    for (var ig = 0; ig < goals.length; ig++) {
        goal_data = goal_data + goals[ig][0].toFixed(9) + ',' + goals[ig][1].toFixed(9);
        if (ig < goals.length - 1)
            goal_data = goal_data + "\r\n";
    }
    
    const a = document.createElement("a");
    a.style.display = "none";
    document.body.appendChild(a);

    a.href = window.URL.createObjectURL(
        new Blob([goal_data], { type: "text/plain" })
    );
    let date = new Date();
    var filename = "goals_" + date.getFullYear() + '_' + date.getMonth() + '_' + date.getDay() + '_' + date.getHours() + '_' + date.getMinutes() + '_' + date.getSeconds();
    a.setAttribute("download", filename);

    a.click();

    window.URL.revokeObjectURL(a.href);
    document.body.removeChild(a);
    
    showNotification(`Successfully saved ${goals.length} navigation goals`, 'success');
}

function clearMarkers() {
    markerLabel = 1;
    if (markers.length == 0)
        return;
    markers.forEach(element => {
        element.setMap(null);
        element = null;
    });
    markers = [];
    if (goalPath) {
        goalPath.setMap(null);
        goalPath = null;
    }
    updateStats();
}


function createRobotMarker(rotation = 0) {

    const wrapper = document.createElement("div");
    wrapper.style.position = "relative";
    wrapper.style.transform = "translate(50%, 50%)"; // center the marker on the map point


    const content = document.createElement("div");
    content.style.width = "40px";
    content.style.height = "40px";
    content.style.display = "flex";
    content.style.alignItems = "center";
    content.style.justifyContent = "center";

    // Apply rotation around center
    content.style.transform = `rotate(${-rotation}deg)`;   // counter-clockwise
    content.style.transformOrigin = "center center";
    content.style.transformBox = "fill-box";

    const svgText = `
<svg
   width="40"
   height="40"
   viewBox="0 0 10.583334 10.583334"
   version="1.1"
   id="svg5"
   xml:space="preserve"
   xmlns="http://www.w3.org/2000/svg">
  <g id="layer1" transform="translate(-90.355415,-71.569598)">
    <path
       style="fill:#2976fa;fill-opacity:1;stroke:#ffffff;stroke-width:0.79375;stroke-linecap:round;stroke-linejoin:round;stroke-dasharray:none;stroke-opacity:1"
       d="m 100.80646,76.861264 c -1.2e-4,-0.180076 -0.26458,-0.264583 -0.26458,-0.264583 l -9.921882,-4.7625 2.38125,5.027084 -2.38125,5.027083 9.921882,-4.7625 c 0,0 0.26471,-0.07704 0.26458,-0.264584 z"
       id="path405" />
  </g>
</svg>
        `;

    content.innerHTML = svgText;
    wrapper.appendChild(content);
    return wrapper;
}


function setRobotMarkerRotation(rotation = 0) {

}
// ==================== ROS CONNECTION ====================

function connectRobot() {
    var address = document.getElementById("robotAddress");
    if (!address) return;
    
    var addressValue = address.value;
    if (document.getElementById('connectButton').innerText == 'Connect') {
        if (isIp(addressValue)) {
            ros = new ROSLIB.Ros({
                url: 'ws://' + addressValue + ':9090'
            });

            ros.on('error', function (error) {
                if (startStopNavigationRef) startStopNavigationRef.disabled = true;
                if (addWaypointRef) addWaypointRef.disabled = true;
                updateConnectionStatus(false);
                showNotification('Connection failed: ' + error, 'error');
                console.log(error);
            });

            ros.on('connection', function () {
                console.log('Connection made!');
                if (startStopNavigationRef) startStopNavigationRef.disabled = false;
                if (addWaypointRef) addWaypointRef.disabled = false;
                updateConnectionStatus(true);
                
                odometryListener = new ROSLIB.Topic({
                    ros: ros,
                    name: '/odometry/map',
                    messageType: 'nav_msgs/Odometry'
                });
                gpsListener = new ROSLIB.Topic({
                    ros: ros,
                    name: '/fix',
                    messageType: 'sensor_msgs/NavSatFix'
                });

                odometryListener.subscribe(function (message) {
                    var q = message.pose.pose.orientation;
                    var pos = message.pose.pose.position;
                    robotOrientation = -Math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)) / Math.PI * 180;
                    robotOrientation = robotOrientation + 90;
                    robotMarker.content.firstChild.style.transform = `rotate(${-robotOrientation}deg)`; // negative angle is counter-clockwise
                });

                moveBaseClient = new ROSLIB.ActionClient({
                    ros: ros,
                    serverName: '/move_base',
                    actionName: 'move_base_msgs/MoveBaseAction'
                });

                gpsListener.subscribe(function (message) {
                    if (robotMarker == null) {

                        robotMarker = new google.maps.marker.AdvancedMarkerElement({
                            position: {
                                lat: message.latitude,
                                lng: message.longitude
                            },
                            zIndex: 0,
                            map: map,
                            gmpClickable: false,
                            gmpDraggable: false,
                            content: createRobotMarker(robotOrientation)
                        });
                        map.setCenter({
                            lat: message.latitude,
                            lng: message.longitude
                        });
                    } else {
                        robotMarker.position  = {
                            lat: message.latitude,
                            lng: message.longitude
                        };
                    }
                });

                document.getElementById('connectButton').innerHTML = '<i class="fas fa-unlink"></i>Disconnect';
            });

            ros.on('close', function () {
                if (odometryListener != null)
                    odometryListener.unsubscribe();
                if (gpsListener != null)
                    gpsListener.unsubscribe();
                console.log('Connection closed.');
                document.getElementById('connectButton').innerHTML = '<i class="fas fa-plug"></i>Connect';
                if (startStopNavigationRef) startStopNavigationRef.disabled = true;
                if (addWaypointRef) addWaypointRef.disalbe = true;
                updateConnectionStatus(false);
            });
        } else {
            showNotification('Robot address is not a valid IP address', 'error');
        }
    } else {
        if (ros != null)
            ros.close();
    }
}

// ==================== NAVIGATION CONTROL ====================

function startStopNavigation() {
    if (startStopNavigationRef && startStopNavigationRef.innerText == "Start Navigation") {
        if (!ros || !ros.isConnected) {
            showNotification("Robot not connected", 'error');
            return;
        }
        if (goals.length == 0) {
            showNotification("No navigation goals set", 'error');
            return;
        }
        if (robotMarker != null) {
            robotLat = robotMarker.position.lat();
            robotLng = robotMarker.position.lng();
            start = [robotLat, robotLng];
        } else {
            showNotification("Cannot get robot current position!", 'error');
            heading = 0;
            return;
        }
        resetMarkers()
        iGoal = 0;
        goal = constructGoal(start, goals[iGoal]);
        markers[iGoal].content = createMarkerContent(iGoal + 1, '#28a745', 30);
        iGoal++;
        goal.on('result', goalResult);
        goal.send();
        startStopNavigationRef.innerHTML = '<i class="fas fa-stop"></i>Stop Navigation'
        if (pauseResumeNavigationRef) pauseResumeNavigationRef.disabled = false
        showNotification('Navigation started', 'success');
        updateStats();
    } else {
        if (goal) {
            goal.cancel();
            iGoal = 0;
            if (startStopNavigationRef) startStopNavigationRef.innerHTML = '<i class="fas fa-play"></i>Start Navigation'
            if (pauseResumeNavigationRef) pauseResumeNavigationRef.disabled = true
            showNotification('Navigation stopped', 'info');
            updateStats();
        }
    }
}

function resetMarkers() {
    markers.forEach((element, index) => {
        element.content = createMarkerContent(index + 1, '#007bff', 30);
    });
}

function goalResult(result) {
    if (goal.status.status == 3) {
        if (iGoal < goals.length) {
            markers[iGoal-1].content = createMarkerContent(markers[iGoal-1].zIndex+1, '#007bff', 30);
            start = goals[iGoal - 1];
            goal = constructGoal(start, goals[iGoal]);
            goal.on('result', goalResult);
            goal.send();
            markers[iGoal].content = createMarkerContent(markers[iGoal].zIndex+1, '#28a745', 30);
            iGoal++;
            showNotification(`Goal ${iGoal-1} reached, navigating to goal ${iGoal}`, 'info');
            updateStats();
        } else if (iGoal == goals.length) {
            resetMarkers();
            if (startStopNavigationRef) startStopNavigationRef.innerHTML = '<i class="fas fa-play"></i>Start Navigation'
            if (pauseResumeNavigationRef) pauseResumeNavigationRef.disabled = true 
            showNotification("Navigation complete!", 'success');
            updateStats();
        }
    }
}

function pauseResumeNavigation() {
    if (pauseResumeNavigationRef && pauseResumeNavigationRef.innerHTML.includes("Resume Navigation")) {
        if (startStopNavigationRef && startStopNavigationRef.innerHTML.includes("Start Navigation")) {
            showNotification("Navigation not started", 'error');
            return
        }
        if (!ros) {
            showNotification("Robot not connected", 'error');
            return;
        }
        if (goals.length == 0) {
            showNotification("No navigation goals set", 'error');
            return;
        }
        if (iGoal > 0) iGoal--;
        goal = constructGoal(start, goals[iGoal]);
        iGoal++;
        goal.on('result', goalResult);
        goal.send();
        pauseResumeNavigationRef.innerHTML = '<i class="fas fa-pause"></i>Pause Navigation'
        showNotification('Navigation resumed', 'success');
    } else {
        if (startStopNavigationRef && startStopNavigationRef.innerHTML.includes("Start Navigation")) {
            showNotification("Navigation not started", 'error');
            return
        }
        if (goal)
            goal.cancel();
        if (pauseResumeNavigationRef) pauseResumeNavigationRef.innerHTML = '<i class="fas fa-play"></i>Resume Navigation'
        showNotification('Navigation paused', 'info');
    }
}

// Goal construction for ROS
function constructGoal(start, goal) {
    console.log("current goal is " + goal);
    var goal_utm = latLng2utm(goal[0], goal[1]);
    var start_utm = latLng2utm(start[0], start[1]);
    heading = Math.atan2(goal_utm[1] - start_utm[1], goal_utm[0] - start_utm[0]);
    var qw, qx, qy, qz;
    [qw, qx, qy, qz] = toQuaternion(0, 0, heading);

    rosGoal = new ROSLIB.Goal({
        actionClient: moveBaseClient,
        goalMessage: {
            target_pose: {
                header: {
                    frame_id: "utm"
                },
                pose: {
                    position: {
                        x: goal_utm[0],
                        y: goal_utm[1],
                        z: 0
                    },
                    orientation: {
                        x: qx,
                        y: qy,
                        z: qz,
                        w: qw
                    }
                }
            }
        }
    });
    console.log(rosGoal);
    return rosGoal;
}

// ==================== UTILITY FUNCTIONS ====================

function isIp(ip) {
    var arrIp = ip.split(".");
    if (arrIp.length !== 4) return false;
    for (let oct of arrIp) {
        if (isNaN(oct) || Number(oct) < 0 || Number(oct) > 255)
            return false;
    }
    return true;
}

// Popup functions
function closeWaypointPopup() {
    document.getElementById('waypointPopup').style.display = 'none';
    document.getElementById('overlay').style.display = 'none';
}

function saveWaypointData() {
    // Implementation for saving waypoint data
    showNotification('Waypoint data saved', 'success');
    closeWaypointPopup();
}
