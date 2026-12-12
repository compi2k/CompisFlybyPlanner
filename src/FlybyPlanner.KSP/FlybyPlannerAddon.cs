using System;
using UnityEngine;
using KSP.UI.Screens;

namespace FlybyPlanner.KSP
{
    [KSPAddon(KSPAddon.Startup.AllGameScenes, false)]
    public class FlybyPlannerAddon : MonoBehaviour
    {
        private ApplicationLauncherButton _toolbarButton;
        private Texture2D _iconTex;
        private FlybyPlannerWindow _window;

        private bool IsSupportedScene =>
            HighLogic.LoadedScene == GameScenes.SPACECENTER ||
            HighLogic.LoadedScene == GameScenes.TRACKSTATION ||
            HighLogic.LoadedScene == GameScenes.EDITOR ||
            HighLogic.LoadedScene == GameScenes.FLIGHT;

        public void Start()
        {
            if (!IsSupportedScene)
            {
                Destroy(this);
                return;
            }

            _window = new FlybyPlannerWindow();
            _window.RefreshSolarSystem();

            GameEvents.onGUIApplicationLauncherReady.Add(OnAppLauncherReady);
            GameEvents.onGUIApplicationLauncherDestroyed.Add(OnAppLauncherDestroyed);

            if (ApplicationLauncher.Ready)
            {
                OnAppLauncherReady();
            }
        }

        private void OnAppLauncherReady()
        {
            if (_toolbarButton != null || ApplicationLauncher.Instance == null) return;

            _iconTex = PorkchopPlotter.CreateToolbarIcon();
            _toolbarButton = ApplicationLauncher.Instance.AddModApplication(
                onTrue: () => { _window.IsVisible = true; _window.RefreshSolarSystem(); },
                onFalse: () => { _window.IsVisible = false; },
                onHover: null,
                onHoverOut: null,
                onEnable: null,
                onDisable: null,
                visibleInScenes:
                    ApplicationLauncher.AppScenes.SPACECENTER |
                    ApplicationLauncher.AppScenes.TRACKSTATION |
                    ApplicationLauncher.AppScenes.VAB |
                    ApplicationLauncher.AppScenes.SPH |
                    ApplicationLauncher.AppScenes.FLIGHT |
                    ApplicationLauncher.AppScenes.MAPVIEW,
                texture: _iconTex);

            if (_window.IsVisible)
            {
                _toolbarButton.SetTrue(false);
            }
        }

        private void OnAppLauncherDestroyed()
        {
            RemoveButton();
        }

        private void RemoveButton()
        {
            if (_toolbarButton != null && ApplicationLauncher.Instance != null)
            {
                ApplicationLauncher.Instance.RemoveModApplication(_toolbarButton);
                _toolbarButton = null;
            }
        }

        public void Update()
        {
            // Optional hotkey: Alt + F to toggle window
            if ((Input.GetKey(KeyCode.LeftAlt) || Input.GetKey(KeyCode.RightAlt)) && Input.GetKeyDown(KeyCode.F))
            {
                if (_window != null)
                {
                    _window.IsVisible = !_window.IsVisible;
                    if (_toolbarButton != null)
                    {
                        if (_window.IsVisible) _toolbarButton.SetTrue(false);
                        else _toolbarButton.SetFalse(false);
                    }
                }
            }
        }

        public void OnGUI()
        {
            _window?.OnGui();
        }

        public void OnDestroy()
        {
            GameEvents.onGUIApplicationLauncherReady.Remove(OnAppLauncherReady);
            GameEvents.onGUIApplicationLauncherDestroyed.Remove(OnAppLauncherDestroyed);
            RemoveButton();
            _window?.Dispose();
            if (_iconTex != null) Destroy(_iconTex);
        }
    }
}
