package org.firstinspires.ftc.teamcode.util;

import java.util.NoSuchElementException;
import java.util.Objects;

public class Option<T> {
    private static final Option<?> NONE = new Option<>(null);

    private final T value;

    private Option(T value) {
        this.value = value;
    }

    public static <T> Option<T> some(T value) {
        return new Option<>(Objects.requireNonNull(value, "Some requires a non-null value"));
    }

    @SuppressWarnings("unchecked")
    public static <T> Option<T> none() {
        return (Option<T>) NONE;
    }

    public boolean isSome() {
        return value != null;
    }

    public boolean isNone() {
        return value == null;
    }

    public T unwrap() {
        if (isNone()) {
            throw new NoSuchElementException("Called unwrap on none()");
        }
        return value;
    }

    public T unwrapOr(T fallback) {
        return isSome() ? value : fallback;
    }
}