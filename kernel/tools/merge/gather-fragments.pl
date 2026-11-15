#!/usr/bin/perl
# Gathers the change fragments into the shared files, for a release (decision 2479). Units write their decisions in
# kernel/docs/decisions.d/<unit>.md and their CHANGELOG lines in <package>/changelog.d/<unit>.md, and renumber.pl
# records each PR's numbering in kernel/tools/merge/decision-map.d/<first number>.txt, so branches never append to
# one file at the same place. This appends:
#   - the decision fragments to kernel/docs/decisions.md, in order of their first decision's number;
#   - the numbering fragments to decision-map.txt, in number order;
#   - each package's CHANGELOG fragments at the top of its "## Unreleased" section, in name order;
# and deletes the fragments. Line endings follow each shared file's. Refuses a decision fragment that still holds a
# placeholder (5000 or more): a branch's numbers are given when its pull request is opened.
# Usage: perl kernel/tools/merge/gather-fragments.pl <repository root>
use strict;
use warnings;

my $repo = shift or die "usage: gather-fragments.pl <repository root>\n";

sub slurp { my ($f) = @_; local $/; open my $h, '<:raw', $f or die "$f: $!"; my $t = <$h>; close $h; return $t; }
sub spew { my ($f, $t) = @_; open my $h, '>:raw', $f or die "$f: $!"; print $h $t; close $h; }
sub eol { my ($t) = @_; return $t =~ /\r\n/ ? "\r\n" : "\n"; }
sub body { my ($t, $nl) = @_; $t =~ s/\r\n/\n/g; $t =~ s/^\s+|\s+$//g; $t =~ s/\n/$nl/g; return $t; }

my @gathered;

# Decisions
my $decisions = "$repo/kernel/docs/decisions.md";
my %first;
for my $f (glob("$repo/kernel/docs/decisions.d/*.md")) {
    my $t = slurp($f);
    die "$f still holds a placeholder decision: open its pull request with pr-unit.sh first\n" if $t =~ /^(\d+)\. /m && grep { $_ >= 5000 } ($t =~ /^(\d+)\. /mg);
    my @n = $t =~ /^(\d+)\. /mg;
    die "$f holds no decision\n" unless @n;
    $first{$f} = $n[0];
}
if (%first) {
    my $all = slurp($decisions);
    my $nl = eol($all);
    $all =~ s/(\r?\n)*\z//;
    for my $f (sort { $first{$a} <=> $first{$b} } keys %first) {
        $all .= $nl . $nl . body(slurp($f), $nl);
        unlink $f or die "$f: $!";
        push @gathered, $f;
    }
    spew($decisions, $all . $nl);
}

# The numbering history
my $map = "$repo/kernel/tools/merge/decision-map.txt";
my @maps = sort { ($a =~ /(\d+)\.txt$/)[0] <=> ($b =~ /(\d+)\.txt$/)[0] } glob("$repo/kernel/tools/merge/decision-map.d/*.txt");
if (@maps) {
    my $all = slurp($map);
    my $nl = eol($all);
    $all =~ s/(\r?\n)*\z//;
    for my $f (@maps) { $all .= $nl . body(slurp($f), $nl); unlink $f or die "$f: $!"; push @gathered, $f; }
    spew($map, $all . $nl);
}

# CHANGELOG lines, under each package's "## Unreleased"
for my $package (qw(kernel modeling sketching)) {
    my @parts = sort glob("$repo/$package/changelog.d/*.md");
    next unless @parts;
    my $changelog = "$repo/$package/CHANGELOG.md";
    my $all = slurp($changelog);
    my $nl = eol($all);
    my $lines = join($nl, map { body(slurp($_), $nl) } @parts);
    $all =~ s/^(## Unreleased[^\r\n]*\r?\n)(\r?\n)?/$1$nl$lines$nl/m or die "$changelog has no \"## Unreleased\" heading\n";
    spew($changelog, $all);
    for (@parts) { unlink $_ or die "$_: $!"; push @gathered, $_; }
}

print scalar(@gathered) ? "Gathered:\n" . join('', map { "  $_\n" } @gathered) : "No fragments to gather.\n";
