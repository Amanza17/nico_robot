#!/usr/bin/env python3
"""Small dependency-free Gemini generateContent client for ROS services."""
import json
import re
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


class GeminiApiError(RuntimeError):
    def __init__(self, status, message):
        self.status = int(status or 0)
        super().__init__(message)


def retryable_status(status):
    return status in (401, 403, 404, 408, 429, 500, 502, 503, 504)


def generate_content(api_key, model, system_prompt, parts, *, max_output_tokens,
                     temperature, timeout):
    if not api_key:
        raise GeminiApiError(0, 'Falta GEMINI_API_KEY')
    if '\n' in api_key or '\r' in api_key:
        raise GeminiApiError(0, 'GEMINI_API_KEY contiene saltos de linea')
    if not re.fullmatch(r'[A-Za-z0-9._-]+', model):
        raise GeminiApiError(0, 'Nombre de modelo Gemini invalido')

    body = {
        'systemInstruction': {'parts': [{'text': system_prompt}]},
        'contents': [{'role': 'user', 'parts': parts}],
        'generationConfig': {
            'temperature': float(temperature),
            'maxOutputTokens': int(max_output_tokens),
        },
    }
    request = Request(
        f'https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent',
        data=json.dumps(body).encode('utf-8'),
        headers={'x-goog-api-key': api_key, 'Content-Type': 'application/json'},
        method='POST')
    try:
        with urlopen(request, timeout=timeout) as response:
            raw = response.read().decode('utf-8')
            status = response.status
    except HTTPError as exc:
        # Do not expose the response body: it may contain request metadata.
        raise GeminiApiError(exc.code, f'Gemini HTTP {exc.code}') from None
    except URLError as exc:
        raise GeminiApiError(0, f'Error de conexion con Gemini: {type(exc.reason).__name__}') from None
    except TimeoutError:
        raise GeminiApiError(0, 'Timeout esperando Gemini') from None

    if status != 200:
        raise GeminiApiError(status, f'Gemini HTTP {status}')
    try:
        payload = json.loads(raw)
        candidates = payload['candidates']
        candidate = candidates[0]
        text = ''.join(part.get('text', '') for part in candidate['content']['parts']).strip()
    except (ValueError, KeyError, IndexError, TypeError):
        raise GeminiApiError(status, 'Respuesta Gemini invalida') from None
    if not text:
        raise GeminiApiError(status, 'Gemini no devolvio texto')
    return text
