"""
Django settings for Rescue Tank Robot project.

Search and Rescue Autonomous Robot System
- Computer Vision for debris detection
- Thermal imaging for human detection
- 5-DOF robotic arm control
- Tank locomotion system
"""

import os
from pathlib import Path
from dotenv import load_dotenv

load_dotenv()

BASE_DIR = Path(__file__).resolve().parent.parent

SECRET_KEY = os.getenv('DJANGO_SECRET_KEY', 'rescue-robot-dev-key-change-in-production')

DEBUG = os.getenv('DEBUG', 'True').lower() == 'true'

ALLOWED_HOSTS = ['*']

# Application definition
INSTALLED_APPS = [
    'django.contrib.admin',
    'django.contrib.auth',
    'django.contrib.contenttypes',
    'django.contrib.sessions',
    'django.contrib.messages',
    'django.contrib.staticfiles',

    # Third party
    'rest_framework',
    'corsheaders',
    'channels',

    # Local apps
    'rescue_robot.api',
    'rescue_robot.control',
]

MIDDLEWARE = [
    'django.middleware.security.SecurityMiddleware',
    'django.contrib.sessions.middleware.SessionMiddleware',
    'corsheaders.middleware.CorsMiddleware',
    'django.middleware.common.CommonMiddleware',
    'django.middleware.csrf.CsrfViewMiddleware',
    'django.contrib.auth.middleware.AuthenticationMiddleware',
    'django.contrib.messages.middleware.MessageMiddleware',
    'django.middleware.clickjacking.XFrameOptionsMiddleware',
]

ROOT_URLCONF = 'rescue_robot.urls'

TEMPLATES = [
    {
        'BACKEND': 'django.template.backends.django.DjangoTemplates',
        'DIRS': [],
        'APP_DIRS': True,
        'OPTIONS': {
            'context_processors': [
                'django.template.context_processors.debug',
                'django.template.context_processors.request',
                'django.contrib.auth.context_processors.auth',
                'django.contrib.messages.context_processors.messages',
            ],
        },
    },
]

WSGI_APPLICATION = 'rescue_robot.wsgi.application'
ASGI_APPLICATION = 'rescue_robot.asgi.application'

# Database
DATABASES = {
    'default': {
        'ENGINE': 'django.db.backends.sqlite3',
        'NAME': BASE_DIR / 'db.sqlite3',
    }
}

# Password validation
AUTH_PASSWORD_VALIDATORS = [
    {'NAME': 'django.contrib.auth.password_validation.UserAttributeSimilarityValidator'},
    {'NAME': 'django.contrib.auth.password_validation.MinimumLengthValidator'},
    {'NAME': 'django.contrib.auth.password_validation.CommonPasswordValidator'},
    {'NAME': 'django.contrib.auth.password_validation.NumericPasswordValidator'},
]

# Internationalization
LANGUAGE_CODE = 'en-us'
TIME_ZONE = 'UTC'
USE_I18N = True
USE_TZ = True

# Static files
STATIC_URL = 'static/'

DEFAULT_AUTO_FIELD = 'django.db.models.BigAutoField'

# CORS settings - allow Raspberry Pi connections
CORS_ALLOW_ALL_ORIGINS = True

# REST Framework settings
REST_FRAMEWORK = {
    'DEFAULT_PERMISSION_CLASSES': [
        'rest_framework.permissions.AllowAny',
    ],
    'DEFAULT_RENDERER_CLASSES': [
        'rest_framework.renderers.JSONRenderer',
    ],
}

# Channels (WebSocket) settings
CHANNEL_LAYERS = {
    'default': {
        'BACKEND': 'channels.layers.InMemoryChannelLayer',
    }
}

# Robot Configuration
ROBOT_CONFIG = {
    # Raspberry Pi connection
    'RASPBERRY_PI_HOST': os.getenv('RPI_HOST', '192.168.1.100'),
    'RASPBERRY_PI_PORT': int(os.getenv('RPI_PORT', 8765)),

    # Arduino serial ports (on Raspberry Pi)
    'ARDUINO_PORTS': {
        'TANK_MOTORS': '/dev/ttyUSB0',
        'ROBOT_ARM': '/dev/ttyUSB1',
        'ENDOSCOPE': '/dev/ttyUSB2',
        'MAIN_CONTROLLER': '/dev/ttyUSB3',
    },
    'ARDUINO_BAUD_RATE': 115200,

    # Camera settings
    'MAIN_CAMERA_INDEX': 0,
    'ENDOSCOPE_CAMERA_INDEX': 1,
    'THERMAL_CAMERA_INDEX': 2,

    # Computer Vision parameters
    'CV_FRAME_WIDTH': 640,
    'CV_FRAME_HEIGHT': 480,
    'CV_FPS': 30,

    # Robotic arm parameters (5-DOF)
    'ARM_DOF': 5,
    'ARM_SERVO_CHANNELS': [0, 1, 2, 3, 4],
    'ARM_HOME_POSITION': [90, 90, 90, 90, 90],
    'ARM_MIN_ANGLES': [0, 15, 0, 0, 0],
    'ARM_MAX_ANGLES': [180, 165, 180, 180, 180],

    # Debris detection thresholds
    'DEBRIS_MIN_AREA': 5000,
    'DEBRIS_MAX_AREA': 100000,
    'DEBRIS_CONTRAST_THRESHOLD': 50,

    # Thermal detection
    'THERMAL_HUMAN_MIN_TEMP': 35.0,
    'THERMAL_HUMAN_MAX_TEMP': 42.0,
    'THERMAL_ALERT_THRESHOLD': 36.5,
}

# Celery Configuration
CELERY_BROKER_URL = os.getenv('CELERY_BROKER_URL', 'redis://localhost:6379/0')
CELERY_RESULT_BACKEND = os.getenv('CELERY_RESULT_BACKEND', 'redis://localhost:6379/0')
