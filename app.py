# backend/app.py
from flask import Flask, jsonify, request
from flask_cors import CORS
from simulation import Simulation

app = Flask(__name__)
CORS(app)

sim = Simulation(seed=42)  # deterministic seed for repeatability

@app.route("/start", methods=["POST"])
def start_sim():
    sim.start()
    return jsonify({"status": "started"}), 200

@app.route("/pause", methods=["POST"])
def pause_sim():
    sim.pause()
    return jsonify({"status": "paused"}), 200

@app.route("/reset", methods=["POST"])
def reset_sim():
    sim.reset()
    return jsonify({"status": "reset"}), 200

@app.route("/get_state", methods=["GET"])
def get_state():
    state = sim.get_state()
    return jsonify(state)

if __name__ == "__main__":
    app.run(debug=True, threaded=True)  # threaded so endpoints are responsive
