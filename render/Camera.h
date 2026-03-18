#pragma once
#include <SFML/Graphics.hpp>

// ------------------------------------------------------------
// Camera
// Wraps an sf::View with pan (arrow keys / middle-mouse drag)
// and zoom (scroll wheel). Call apply() before drawing world
// objects, then applyUI() before drawing HUD elements.
// ------------------------------------------------------------
class Camera {
public:
    Camera(float windowWidth, float windowHeight)
        : windowW_(windowWidth)
        , windowH_(windowHeight)
        , zoom_(1.0f)
    {
        view_.setSize(windowWidth, windowHeight);
        view_.setCenter(windowWidth / 2.0f, windowHeight / 2.0f);
    }

    void handleEvent(const sf::Event& event) {
        // Scroll wheel zoom
        if (event.type == sf::Event::MouseWheelScrolled) {
            float factor = (event.mouseWheelScroll.delta > 0) ? 0.85f : 1.15f;
            zoom_ *= factor;
            zoom_  = std::clamp(zoom_, 0.05f, 10.0f);
            view_.zoom(factor);
        }

        // Middle mouse drag — start
        if (event.type == sf::Event::MouseButtonPressed &&
            event.mouseButton.button == sf::Mouse::Middle) {
            dragging_    = true;
            dragStart_   = { event.mouseButton.x, event.mouseButton.y };
        }

        // Middle mouse drag — end
        if (event.type == sf::Event::MouseButtonReleased &&
            event.mouseButton.button == sf::Mouse::Middle) {
            dragging_ = false;
        }

        // Middle mouse drag — move
        if (event.type == sf::Event::MouseMoved && dragging_) {
            sf::Vector2i current = { event.mouseMove.x, event.mouseMove.y };
            sf::Vector2f delta   = {
                static_cast<float>(dragStart_.x - current.x) * zoom_,
                static_cast<float>(dragStart_.y - current.y) * zoom_
            };
            view_.move(delta);
            dragStart_ = current;
        }
    }

    void handleRealtimeInput(float dt) {
        const float panSpeed = 400.0f * zoom_;

        sf::Vector2f delta(0.f, 0.f);
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Left)  ||
            sf::Keyboard::isKeyPressed(sf::Keyboard::A))     delta.x -= panSpeed * dt;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Right) ||
            sf::Keyboard::isKeyPressed(sf::Keyboard::D))     delta.x += panSpeed * dt;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Up)    ||
            sf::Keyboard::isKeyPressed(sf::Keyboard::W))     delta.y -= panSpeed * dt;
        if (sf::Keyboard::isKeyPressed(sf::Keyboard::Down)  ||
            sf::Keyboard::isKeyPressed(sf::Keyboard::S))     delta.y += panSpeed * dt;

        view_.move(delta);
    }

    // Center on a world-space x position (used to follow a vehicle)
    void centerOnX(float worldX) {
        auto c = view_.getCenter();
        view_.setCenter(worldX, c.y);
    }

    void apply(sf::RenderWindow& window) const { window.setView(view_); }

    void applyUI(sf::RenderWindow& window) const {
        sf::View ui;
        ui.setSize(windowW_, windowH_);
        ui.setCenter(windowW_ / 2.f, windowH_ / 2.f);
        window.setView(ui);
    }

    float zoom()         const { return zoom_; }
    sf::View& view()           { return view_; }
    const sf::View& view() const { return view_; }

private:
    sf::View     view_;
    float        windowW_, windowH_;
    float        zoom_;
    bool         dragging_ = false;
    sf::Vector2i dragStart_;
};
