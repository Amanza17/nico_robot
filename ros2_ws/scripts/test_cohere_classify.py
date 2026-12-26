#!/usr/bin/env python3
"""Small standalone test for Cohere's classification endpoint."""
import json
import os
import sys
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


def main():
    api_key = os.getenv('COHERE_API_KEY')
    if not api_key:
        print('Falta COHERE_API_KEY. Ejemplo: export COHERE_API_KEY="..."', file=sys.stderr)
        return 2

    # Cohere Classify needs at least two examples for each label.
    payload = {
        'inputs': ['llevame a la cocina porfa'],
        'examples': [
            {'text': 'llevame al dormitorio', 'label': 'navegacion'},
            {'text': 'quiero ir a la plaza mayor', 'label': 'navegacion'},
            {'text': 'busca mis llaves', 'label': 'busqueda'},
            {'text': 'encuentra el movil que he perdido', 'label': 'busqueda'},
        ],
    }
    request = Request(
        'https://api.cohere.com/v1/classify',
        data=json.dumps(payload).encode('utf-8'),
        headers={
            'Authorization': f'Bearer {api_key}',
            'Content-Type': 'application/json',
            'Accept': 'application/json',
        },
        method='POST',
    )

    try:
        with urlopen(request, timeout=20) as response:
            result = json.load(response)
    except HTTPError as error:
        detail = error.read().decode('utf-8', errors='replace')
        print(f'Cohere devolvio HTTP {error.code}: {detail}', file=sys.stderr)
        return 1
    except URLError as error:
        print(f'Error de conexion con Cohere: {error.reason}', file=sys.stderr)
        return 1

    classification = result['classifications'][0]
    print(f"Texto: {classification['input']}")
    print(f"Prediccion: {classification['prediction']}")
    print(f"Confianza: {classification['confidence']:.4f}")
    print('\nPuntuaciones por etiqueta:')
    for label, values in classification['labels'].items():
        print(f"  {label}: {values['confidence']:.4f}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
