from flask import Flask, request, jsonify
from flask_cors import CORS
from pathfinder import AStar
import os

app = Flask(__name__)
CORS(app)  # Enable CORS for React frontend

@app.route('/api/find-path', methods=['POST'])
def find_path():
    data = request.json
    grid = data.get('grid')
    start = tuple(data.get('start'))
    goal = tuple(data.get('goal'))
    allow_diagonal = data.get('allowDiagonal', True)

    if not grid or not start or not goal:
        return jsonify({'error': 'Missing required fields'}), 400

    pathfinder = AStar(grid, allow_diagonal=allow_diagonal)
    result = pathfinder.find_path(start, goal)

    return jsonify({
        'path': result['path'],
        'visited': result['visited']
    })


@app.route('/api/health', methods=['GET'])
def health():
    return jsonify({'status': 'ok'})

if __name__ == '__main__':
    port = int(os.environ.get('PORT', 5000))
    app.run(debug=True, host='0.0.0.0', port=port)
