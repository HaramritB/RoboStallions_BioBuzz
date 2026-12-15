{
  "version": "2.0.0",
  "timestamp": "2026-12-06T12:00:00.000000Z",
  "startPoint": {
    "x": 54.6728,
    "y": 8.3303,
    "headingDeg": 270,
    "name": "start",
    "locked": false
  },
  "lines": [
    {
      "kind": "atomic",
      "id": "autopath-seg-1",
      "name": "Path 1 - to wall",
      "endPoint": {
        "x": 7.4387,
        "y": 15.6441,
        "name": "point1"
      },
      "controlPoints": [
        {
          "x": 37.8335,
          "y": 44.6525
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 270
      },
      "color": "#4e79a7",
      "locked": false,
      "waitBeforeMs": 2900,
      "waitAfterMs": 0,
      "waitBeforeName": "Preload volley (~2.9 s: spin-up, 0.1 s reversal, 1.6 s feed)",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-2",
      "name": "Path 2 - into wall balls",
      "endPoint": {
        "x": 7.346,
        "y": 3.0739,
        "name": "point2"
      },
      "controlPoints": [],
      "heading": {
        "type": "tangential",
        "reverse": false
      },
      "color": "#f28e2b",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 700,
      "waitBeforeName": "",
      "waitAfterName": "Wall stall (<=0.35 s) + pause 0.35 s, intake on (no shuffle)"
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-8",
      "name": "Path 3 - back off wall",
      "endPoint": {
        "x": 7.2845,
        "y": 15.5174,
        "name": "point3"
      },
      "controlPoints": [],
      "heading": {
        "type": "tangential",
        "reverse": true
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-9",
      "name": "Path 4",
      "endPoint": {
        "x": 26.4473,
        "y": 15.5231,
        "name": "point4"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": -90
      },
      "color": "#4e79a7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-10",
      "name": "Path 5 - to 2nd shot",
      "endPoint": {
        "x": 59.3283,
        "y": 124.8302,
        "name": "point5"
      },
      "controlPoints": [
        {
          "x": 16.3139,
          "y": 96.4996
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": -90,
        "endDeg": 90
      },
      "color": "#f28e2b",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-wall-in",
      "name": "Path 5b - into wall (volley 2)",
      "endPoint": {
        "x": 59.3283,
        "y": 136.6698,
        "name": "wall"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#e15759",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 2600,
      "waitBeforeName": "Pickup speed; stop on wall contact (<=0.35 s stall)",
      "waitAfterName": "Volley 2 at fixed 3100 RPM (spin-up, 1.6 s feed, 0.5 s hold); gate closes after it"
    },
    {
      "kind": "atomic",
      "id": "autopath-wall-back",
      "name": "Path 5c - back to point 5",
      "endPoint": {
        "x": 59.3283,
        "y": 124.8302,
        "name": "point5"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#76b7b2",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-11",
      "name": "Path 6 - under FLOWER",
      "endPoint": {
        "x": 46.3331,
        "y": 112.0792,
        "name": "point6"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#59a14f",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-seg-12",
      "name": "Path 7 - FLOWER intake",
      "endPoint": {
        "x": 46.4542,
        "y": 139.1063,
        "name": "point7"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#edc948",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "Flower ON; collecting through the FLOWER pickup",
      "waitAfterName": "FLOWER stall (<=1 s), then slight shuffle (collecting)"
    },
    {
      "kind": "atomic",
      "id": "autopath-flower-shuffle-1",
      "name": "FLOWER shuffle 1 - right",
      "endPoint": {
        "x": 48.4525,
        "y": 139.2402,
        "name": "right"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-flower-shuffle-2",
      "name": "FLOWER shuffle 2 - left",
      "endPoint": {
        "x": 46.851,
        "y": 140.4814,
        "name": "left"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-flower-shuffle-3",
      "name": "FLOWER shuffle 3 - center",
      "endPoint": {
        "x": 45.69,
        "y": 139.3142,
        "name": "center"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-flower-shuffle-4",
      "name": "FLOWER shuffle 4 - back",
      "endPoint": {
        "x": 46.4073,
        "y": 138.1317,
        "name": "back"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "autopath-flower-shuffle-5",
      "name": "FLOWER shuffle 5 - push",
      "endPoint": {
        "x": 47.0358,
        "y": 138.5585,
        "name": "push"
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "color": "#ff9da7",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 2500,
      "waitBeforeName": "",
      "waitAfterName": "Volley 3 at the FLOWER, fixed 3090 RPM (stopped; aim + spin-up, 1.6 s feed; shortened/skipped to park by 26.7 s)"
    },
    {
      "kind": "atomic",
      "id": "autopath-park",
      "name": "Path 14 - park",
      "endPoint": {
        "x": 9.91,
        "y": 114.85,
        "name": "point14"
      },
      "controlPoints": [
        {
          "x": 47.1078,
          "y": 90.981
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 90
      },
      "color": "#b07aa1",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "Leave by 26.7 s after START",
      "waitAfterName": "Parked"
    }
  ],
  "shapes": [
    {
      "id": "biobuzz-red-hive",
      "name": "Red HIVE",
      "vertices": [
        {
          "x": 46,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 91.4
        },
        {
          "x": 46,
          "y": 91.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-blue-hive",
      "name": "Blue HIVE",
      "vertices": [
        {
          "x": 96.5,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 50
        },
        {
          "x": 96.5,
          "y": 50
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-top",
      "name": "Scoring-Side FLOWER",
      "vertices": [
        {
          "x": 43.4,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 139.4
        },
        {
          "x": 46.75,
          "y": 137.7
        },
        {
          "x": 43.4,
          "y": 139.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-flower-right",
      "name": "Blue Alliance FLOWER",
      "vertices": [
        {
          "x": 141.5,
          "y": 98.1
        },
        {
          "x": 139.4,
          "y": 98.1
        },
        {
          "x": 137.7,
          "y": 94.75
        },
        {
          "x": 139.4,
          "y": 91.4
        },
        {
          "x": 141.5,
          "y": 91.4
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-bottom",
      "name": "Audience-Side FLOWER",
      "vertices": [
        {
          "x": 91.15,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 2.1
        },
        {
          "x": 94.5,
          "y": 3.8
        },
        {
          "x": 91.15,
          "y": 2.1
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-left",
      "name": "Red Alliance FLOWER",
      "vertices": [
        {
          "x": 0,
          "y": 50.35
        },
        {
          "x": 2.1,
          "y": 50.35
        },
        {
          "x": 3.8,
          "y": 47
        },
        {
          "x": 2.1,
          "y": 43.65
        },
        {
          "x": 0,
          "y": 43.65
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    }
  ],
  "sequence": [
    {
      "kind": "path",
      "lineId": "autopath-seg-1"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-2"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-8"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-9"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-10"
    },
    {
      "kind": "path",
      "lineId": "autopath-wall-in"
    },
    {
      "kind": "path",
      "lineId": "autopath-wall-back"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-11"
    },
    {
      "kind": "path",
      "lineId": "autopath-seg-12"
    },
    {
      "kind": "path",
      "lineId": "autopath-flower-shuffle-1"
    },
    {
      "kind": "path",
      "lineId": "autopath-flower-shuffle-2"
    },
    {
      "kind": "path",
      "lineId": "autopath-flower-shuffle-3"
    },
    {
      "kind": "path",
      "lineId": "autopath-flower-shuffle-4"
    },
    {
      "kind": "path",
      "lineId": "autopath-flower-shuffle-5"
    },
    {
      "kind": "path",
      "lineId": "autopath-park"
    }
  ],
  "fieldPoints": [],
  "robot": {
    "rLength": 16.6605,
    "rWidth": 17.6654
  },
  "activePaths": []
}