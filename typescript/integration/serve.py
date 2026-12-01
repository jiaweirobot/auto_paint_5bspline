from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from functools import partial
from pathlib import Path
import argparse

class Handler(SimpleHTTPRequestHandler):
    extensions_map = {**SimpleHTTPRequestHandler.extensions_map, '.mjs': 'text/javascript', '.js': 'text/javascript'}

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8001)
    args = parser.parse_args()
    root = str(Path(__file__).resolve().parent)
    print(f'Open http://localhost:{args.port}/example.html', flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), partial(Handler, directory=root)).serve_forever()
