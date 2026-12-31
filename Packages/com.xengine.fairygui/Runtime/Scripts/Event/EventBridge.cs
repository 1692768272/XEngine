// This file is part of the FairyGUI package for the XEngine Game Engine.
// Licensed under the MIT License. See the LICENSE file in the project root for details.
// Ported from FairyGUI-unity (MIT License).

using System;
using XEngine.Runtime;

namespace FairyGUI
{
    internal class EventBridge
    {
        public EventDispatcher owner;

        private EventCallback0? _callback0;
        private EventCallback1? _callback1;
        private EventCallback1? _captureCallback;
        internal bool _dispatching;

        public EventBridge(EventDispatcher owner)
        {
            this.owner = owner;
        }

        public void AddCapture(EventCallback1 callback)
        {
            _captureCallback -= callback;
            _captureCallback += callback;
        }

        public void RemoveCapture(EventCallback1 callback)
        {
            _captureCallback -= callback;
        }

        public void Add(EventCallback1 callback)
        {
            _callback1 -= callback;
            _callback1 += callback;
        }

        public void Remove(EventCallback1 callback)
        {
            _callback1 -= callback;
        }

        public void Add(EventCallback0 callback)
        {
            _callback0 -= callback;
            _callback0 += callback;
        }

        public void Remove(EventCallback0 callback)
        {
            _callback0 -= callback;
        }

        public bool isEmpty => _callback1 == null && _callback0 == null && _captureCallback == null;

        public void Clear()
        {
            _callback1 = null;
            _callback0 = null;
            _captureCallback = null;
        }

        public void CallInternal(EventContext context)
        {
            _dispatching = true;
            context.sender = owner;
            try
            {
                if (_callback1 != null)
                    _callback1(context);
                if (_callback0 != null)
                    _callback0();
            }
            // Reported here instead of thrown to the caller: touch handling and controller switching dispatch
            // through this method, and an exception would leave them half done. The finger's touch slot would
            // stay taken; where every touch gets a new id (browsers), the screen is dead after five errors.
            catch (Exception exception)
            {
                Debug.LogException(exception);
            }
            finally
            {
                _dispatching = false;
            }
        }

        public void CallCaptureInternal(EventContext context)
        {
            if (_captureCallback == null)
                return;

            _dispatching = true;
            context.sender = owner;
            try
            {
                _captureCallback(context);
            }
            catch (Exception exception)
            {
                Debug.LogException(exception);
            }
            finally
            {
                _dispatching = false;
            }
        }
    }
}
